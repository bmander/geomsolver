//! **A wall's fold, solved as a curve** (#1121 §1): where a contact wall's map from its parameters
//! is singular, its edge of regression — the undercut's limit line.
//!
//! A wall `W(u, s) = M(s) S(P(a(u, s), t(u)))` sweeps a strip's contact curve, `g = n · v = 0`
//! (`family::Run::Contact`). At its point the tool's distance from a fixed point of space runs on
//! at `−n · v`, nought, and turns at `F″` (`smooth::second_rate`): where `F″ > 0` the tool at its
//! own neighbouring instants stands off the point, and the wall may bound; where `F″ < 0` it holds
//! the point inside, and the wall is its sheet past its fold, buried. The fold is the curve
//! `F″ = 0` over the wall's `(u, s)` — with `g = 0`, which every point of the wall solves by
//! construction, the pair of equations `{g = 0, F″ = 0}` in the strip's `(a, t)` and the instant.
//!
//! **Read** (`Folding::value`): at `(u, s)` the root `a` on the line `t(u)` under the motion's own
//! twist at `s` — polished from the wall's numbers' root, the twist exact rather than its stations'
//! quintic — and `F″` there, turned outward and divided by the size of the terms it is made of, so
//! a fold is solved to the rounding whatever the tool's size or speed.
//!
//! **Found** (`Folding::folds`), every fold of the wall and none missed: the fold is the zero set
//! of `Field` over the wall's square, traced by `zero_set::isolated`, whose search for what does not
//! reach the square's edge is proved by `Field::bound` — over a cell, `H` and its gradient enclosed
//! (`H`, `F″` times a positive factor and with no division in it, a polynomial in the surface's
//! partials and the twist's, read in `util::taylor`'s series over the cell's box: `jets::surface`,
//! `jets::twist`), the contact `a` over the cell enclosed first by the interval Newton step on
//! `g`. A cell where `H` misses nought holds no fold; one where it runs one way along a parameter
//! holds no closed fold, and its edges' roots are isolated by the bound; so a fold however small is
//! traced, and a cell no bound settles is refused by name. Where a surface or a motion has no
//! series (`jets`' None) the search samples, and the folds are found but not proved whole
//! (`Folds::proved`). Each point traced is polished onto `F″ = 0`; each fold is laid as a C¹ cubic
//! through its points posed (`Fold::curve`), each span halved at the fold's own point midway while
//! the cubic stands off it by more than a quarter of the tolerance — its image on the wall the
//! points' `(u, s)`.
use crate::family::{Across,Sheet};
use crate::geom::{Curve,Uv};
use crate::jets::{self,Coef,S};
use crate::util::interval::Num;
use crate::util::model::Model;
use crate::util::taylor::Tay;
use crate::trajectory::{Trajectory,Twist};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};
use super::closed::Unbuilt;

type V = [f64;3];

/// What `F″`, divided by the size of its terms, is read as nought within: a fold point solved.
pub const SOLVED: f64 = 1e-12;
/// What the fold's field is traced to (`zero_set::Question::tol`) in the wall's scaled parameters,
/// before each point is polished onto the fold.
const TRACE: f64 = 1e-7;
/// The longest step along the fold, and the spacing at which a part of the wall no bound answers is
/// sampled (`zero_set::Question::feature`), in the wall's scaled parameters.
const FEATURE: f64 = 1./32.;
/// How long the roll's scaled parameter reads beside the way across for every unit of the roll's
/// width (`Field::surface`): a roll of a whole turn read some twenty-five times the way across.
const STRETCH: f64 = 4.;
/// The step a difference of `F″` is read over, in the wall's scaled parameters.
const DIFF: f64 = 1e-6;
/// How far below nought `F″`, over its terms, stands for a wall's point to be read past its fold
/// (the strip road's `keep`): within it, its burial says.
pub const BEYOND: f64 = 1e-9;
/// The most times a span of a fold's laid curve is halved.
const MOST_HALVINGS: usize = 24;

/// **A wall read for its fold**: the strip its contact runs on, whether the strip's surface's own
/// normal points out of the tool (`1`) or into it (`−1`), the motion, and the wall.
pub struct Folding<'a> { pub across: &'a Across,pub outward: f64,pub path: &'a Trajectory,pub sheet: &'a Sheet }

/// **A fold point**: where on the wall, `(u, s)`; where it touches in the strip, `(a, t)`; the
/// point in space; `F″` there over the size of its terms; and `g` over the size of its own —
/// `|Su × Sv| (|ω| |x| + |v₀|)` — both nought where the point is solved.
#[derive(Clone,Copy,Debug)]
pub struct Point { pub us: Uv,pub at: Uv,pub x: V,pub value: f64,pub contact: f64 }

/// **A wall's fold**: its points in order along it, whether it closes, and the curve laid through
/// them posed (`curve`), its parameter their chord length.
#[derive(Clone,Debug)]
pub struct Fold { pub points: Vec<Point>,pub closed: bool,pub curve: Option<Curve> }

impl Folding<'_> {
    /// The wall's roll.
    fn roll(&self) -> [f64;2] { self.sheet.span() }

    /// `(u, s)` from the wall's parameters scaled to the unit square, and back.
    fn unscaled(&self,z: Uv) -> Uv { let [a,b] = self.roll(); [z[0],a+(b-a)*z[1]] }
    fn scaled(&self,us: Uv) -> Uv { let [a,b] = self.roll(); [us[0],(us[1]-a)/(b-a)] }

    /// **The fold's reading at `(u, s)`** (see the module): where it touches in the strip, its
    /// point, and `F″` over its terms' size. None where the contact or its normal is not read.
    pub fn read(&self,us: Uv) -> Option<Point> {
        let (a0,t) = self.sheet.contact_seed(us)?;
        let w = Twist::body(self.path.at(us[1]).ok()?);
        let dw = super::general::rate(self.path,us[1]).ok()?;
        let a = self.across.root(t,w.omega,w.v0,a0);
        let uv = self.across.uv(a,t).0;
        let (f,terms) = super::smooth::second_rate(&self.across.surface,uv,&w,&dw)?;
        let (y,su,sv) = self.across.surface.d1(uv);
        let size = norm(cross(su,sv))*(norm(w.omega)*norm(y)+norm(w.v0));
        let contact = self.across.g_at(a,t,w.omega,w.v0)/size.max(f64::MIN_POSITIVE);
        let x = self.path.pose(us[1]).ok()?.point(y);
        Some(Point {us,at:[a,t],x,value:self.outward*f/terms.max(f64::MIN_POSITIVE),contact})
    }

    /// `F″` over its terms at `z`, the wall's scaled parameters.
    fn value(&self,z: Uv) -> Option<f64> { self.read(self.unscaled(z)).map(|p| p.value) }

    /// `F″`'s gradient at `z`, by central differences — one-sided at the square's edge, the wall
    /// read nowhere past its roll.
    fn gradient(&self,z: Uv) -> Option<Uv> {
        let d = |k: usize| -> Option<f64> {
            let (mut p,mut m) = (z,z);
            p[k] = (z[k]+DIFF).min(z[k].max(1.));
            m[k] = (z[k]-DIFF).max(z[k].min(0.));
            if !(p[k] > m[k]) { return None }
            Some((self.value(p)?-self.value(m)?)/(p[k]-m[k]))
        };
        Some([d(0)?,d(1)?])
    }

    /// **The contact's `g` and the fold's `H` in series at `(a, t, s)`** (`Field`, the module):
    /// `X = S(P(a, t))` and its partials in the strip's own `(a, t)`, the body twist `(ω, v₀)` of
    /// the motion's pose and its rate by `s` (`jets::twist`), `n = X_a × X_t`, `v = v₀ + ω × X`;
    /// `g = n · v`; with `A`, `B` the tangential velocity's components in `(X_a, X_t)` times the
    /// Gram determinant `D`, the fold is `H = A g_a + B g_t − D g_s`. Indeed at
    /// contact `v` is tangent, so differentiating `n · X_i = 0` gives
    /// `n_i · v = −n · (A X_ia + B X_it)/D`. Thus `H = D |n| F″` up to orientation.
    /// Reusing the derivatives of g avoids a second fundamental form and a
    /// second power of D, both expensive and wide over a box.
    fn series<C: Coef>(&self,a: C,t: C,s: C) -> Option<(S<C>,S<C>)> {
        let across = self.across;
        let (a,t) = (Tay::var(0,a),Tay::var(1,t));
        let (c0,c1) = (side(across,0,a)?,side(across,1,a)?);
        let c = c0+t*(c1-c0);
        let (u,v) = if across.along == 0 { (a,c) } else { (c,a) };
        let jac = (u.d(0)*v.d(1)-u.d(1)*v.d(0)).iv();
        if jac.has_zero() { return None }
        let turn = if jac.lo() > 0. { self.outward } else { -self.outward };
        let x = jets::surface(&across.surface,u,v)?;
        let (omega,v0) = jets::twist(self.path,s,2)?;
        let (g,h,_) = super::envelope::contact_fold(x,omega,v0);
        Some((g,h.scaled(turn)))
    }

    /// **Newton's method onto the fold from `z`**, each step along `F″`'s gradient (the least
    /// step), or along `along` alone where given — a point held to a line. None where it does not
    /// settle within `SOLVED`: `F″`'s surface partials are each kind's own (`smooth::partials`), not
    /// differenced, so its rounding is far below that.
    fn onto(&self,mut z: Uv,along: Option<Uv>) -> Option<Uv> {
        for _ in 0..16 {
            let v = self.value(z)?;
            if v.abs() <= SOLVED { return Some(z) }
            let g = self.gradient(z)?;
            let step = match along {
                Some(d) => { let r = g[0]*d[0]+g[1]*d[1]; if !(r.abs() > 0.) { return None } [d[0]*v/r,d[1]*v/r] }
                None => { let gg = g[0]*g[0]+g[1]*g[1]; if !(gg > 0.) { return None } [g[0]*v/gg,g[1]*v/gg] }
            };
            z = [z[0]-step[0],z[1]-step[1]];
            if !(z[0].is_finite() && z[1].is_finite()) { return None }
        }
        (self.value(z)?.abs() <= SOLVED).then_some(z)
    }

    /// The fold's tangent at `z`, square to `F″`'s gradient, unit, turned along `way`.
    fn tangent(&self,z: Uv,way: Uv) -> Option<Uv> {
        let g = self.gradient(z)?;
        let l = g[0].hypot(g[1]);
        if !(l > 0.) { return None }
        let t = [-g[1]/l,g[0]/l];
        Some(if t[0]*way[0]+t[1]*way[1] < 0. { [-t[0],-t[1]] } else { t })
    }

    /// The two sides of a fold share a single rail in parameter space.
    /// Construct its image directly from the tangent of F″ = 0, scaled
    /// by the speed on the wall. Inverting the wall at this rail would
    /// require the inverse of a rank-one Jacobian.
    pub(super) fn rail_image(&self,fold: &Fold,run: &[f64]) -> Option<Curve> {
        let [a,b] = self.roll();
        let mut poles = Vec::new();
        let mut knots = vec![run[0];4];
        for (i,p) in fold.points.iter().enumerate() {
            let t = self.tangent(self.scaled(p.us),[1.,0.])?;
            let (_,u,s) = self.sheet.d1(p.us);
            let rate = [t[0],(b-a)*t[1],0.];
            let velocity = add(scale(u,rate[0]),scale(s,rate[1]));
            let speed = norm(velocity);
            if !(speed > 0.) { return None }
            let way = fold.curve.as_ref()?.d1(run[i]).1;
            let d = scale(rate,if dot(velocity,way) > 0. { 1./speed } else { -1./speed });
            let uv = [p.us[0],p.us[1],0.];
            if i > 0 { poles.push(sub(uv,scale(d,(run[i]-run[i-1])/3.))) }
            if i == 0 || i+1 == run.len() { poles.push(uv) } else { knots.extend([run[i];2]) }
            if i+1 < run.len() { poles.push(add(uv,scale(d,(run[i+1]-run[i])/3.))) }
        }
        knots.extend([*run.last()?;4]);
        let curve = crate::nurbs::BSpline::new(3,knots,poles).ok()?;
        Some(Curve::BSpline(std::sync::Arc::new(curve)))
    }

    /// **The wall's folds** (see the module), each laid within `tol`: the zero set of the fold's
    /// field (`Field`) over the wall traced by `zero_set::isolated`, each point it returns polished onto
    /// the fold — one on the square's edge held there — and each open fold run the way the roll
    /// runs. Refused by name where the field's bound leaves a cell unsettled.
    pub fn folds(&self,tol: f64) -> Result<Folds,Unbuilt> {
        let field = Field::new(self);
        let q = crate::zero_set::Question {rect:[[0.,1.],[0.,1.]],edges:&[],seeds:&[],tol:TRACE,feature:FEATURE};
        let traced = if field.bounded() { crate::zero_set::isolated(&field,&q)? }
            else { crate::zero_set::trace(&field,&q)? };
        let search = traced.search;
        if field.ends.is_some() && !search.unresolved.is_empty() {
            let at: Vec<[Uv;2]> = search.unresolved.iter().map(|c| [self.unscaled([c[0][0],c[1][0]]),self.unscaled([c[0][1],c[1][1]])]).collect();
            return Err(Unbuilt::failed(format!("fold: a wall's fold not proved whole: {} cells of it unsettled, the first from {:?} to {:?}",
                at.len(),at[0][0],at[0][1])))
        }
        let proved = field.ends.is_some() && search.sampled == 0;
        let mut out = Vec::new();
        for piece in traced.pieces {
            if piece.ends.contains(&crate::zero_set::End::Undefined) {
                return Err(Unbuilt::failed("fold: a trace ended inside the wall"))
            }
            let closed = piece.closed();
            let mut zs = piece.uv;
            if closed { zs.pop(); }
            let mut points = Vec::with_capacity(zs.len());
            for z in zs {
                // (a point on the square's edge held to it)
                let along = (0..2).find(|&k| z[k] == 0. || z[k] == 1.).map(|k| if k == 0 { [0.,1.] } else { [1.,0.] });
                let p = self.onto(z,along).and_then(|z| self.read(self.unscaled(z)))
                    .ok_or_else(|| Unbuilt::failed(format!("fold: a wall's fold not solved from its point at {:?}",self.unscaled(z))))?;
                points.push(p);
            }
            if points.len() < 2 { continue }
            let (first,last) = (points[0].us,points[points.len()-1].us);
            if !closed && (last[1],last[0]) < (first[1],first[0]) { points.reverse() }
            let (points,curve) = self.laid(points,closed,tol);
            if let Some(p) = points.iter().find(|p| !(p.contact.abs() <= SOLVED && p.value.abs() <= SOLVED)) {
                return Err(Unbuilt::failed(format!("fold: unsolved at {:?}: g {}, F″ {}",p.us,p.contact,p.value)))
            }
            out.push(Fold {points,closed,curve});
        }
        Ok(Folds {folds:out,proved})
    }

    /// **`fold` through `p`**, a point of it at `us` on the wall found by itself (`leaving`): added
    /// where it comes in the fold's order, any of its points within `tol` of it but an end left
    /// out, or in place of the end it stands at, and the fold laid again. `fold` as it was where
    /// the wall's reading at that instant does not settle within `tol` of `p`.
    pub(super) fn through(&self,fold: Fold,us: Uv,p: V,tol: f64) -> Fold {
        let z = self.scaled(us);
        let Some(mut at) = self.onto(z,Some([1.,0.])).and_then(|z| self.read(self.unscaled(z))) else { return fold };
        if distance(at.x,p) > tol { return fold }
        at.x = p;
        let mut points = fold.points.clone();
        if fold.closed { points.pop(); }
        let n = points.len();
        let zs: Vec<Uv> = points.iter().map(|p| self.scaled(p.us)).collect();
        let away = |i: usize| -> f64 {
            let (a,b) = (zs[i],zs[(i+1)%n]);
            let d = [b[0]-a[0],b[1]-a[1]];
            let l = d[0]*d[0]+d[1]*d[1];
            let f = if l > 0. { (((z[0]-a[0])*d[0]+(z[1]-a[1])*d[1])/l).clamp(0.,1.) } else { 0. };
            (a[0]+d[0]*f-z[0]).hypot(a[1]+d[1]*f-z[1])
        };
        let Some(i) = (0..if fold.closed { n } else { n-1 }).min_by(|&i,&j| away(i).total_cmp(&away(j))) else { return fold };
        if away(i) > FEATURE { return fold }
        points.insert(i+1,at);
        let near = |q: &Point| distance(q.x,p) <= tol;
        if !fold.closed && i == 0 && near(&points[0]) { points.remove(0); }
        else if !fold.closed && i+2 == n && near(&points[i+2]) { points.pop(); }
        let mut kept = 0usize;
        let last = points.len()-1;
        points.retain(|q| { let k = kept; kept += 1; q.x == p || !near(q) || (!fold.closed && (k == 0 || k == last)) });
        let (points,curve) = self.laid(points,fold.closed,tol);
        Fold {points,closed:fold.closed,curve}
    }

    /// **A fold laid as a curve** (`Fold::curve`): the C¹ cubic through its points posed, with the
    /// fold's own tangents there carried onto the wall (`W_u u′ + W_s s′`), each span halved at the
    /// fold's point midway — held to the line through the span's middle square to it — while the
    /// cubic's middle stands off it by more than a quarter of `tol`; its parameter the chord length.
    fn laid(&self,mut points: Vec<Point>,closed: bool,tol: f64) -> (Vec<Point>,Option<Curve>) {
        if closed { points.push(points[0]) }
        let unit = |p: &Point,way: V| -> Option<V> {
            let z = self.scaled(p.us);
            let t = self.tangent(z,[1.,0.])?;
            let [a,b] = self.roll();
            let (_,wu,ws) = self.sheet.d1(p.us);
            let d = add(scale(wu,t[0]),scale(ws,t[1]*(b-a)));
            let d = crate::util::space::normalised(d)?;
            Some(if dot(d,way) < 0. { scale(d,-1.) } else { d })
        };
        let chord = |points: &[Point],i: usize| if i+1 < points.len() { sub(points[i+1].x,points[i].x) } else { sub(points[i].x,points[i-1].x) };
        let mut tangents: Vec<Option<V>> = (0..points.len()).map(|i| unit(&points[i],chord(&points,i))).collect();
        let cubic = |a: V,ta: V,b: V,tb: V,f: f64| -> V {
            let h = distance(a,b);
            let (p1,p2) = (add(a,scale(ta,h/3.)),sub(b,scale(tb,h/3.)));
            let g = 1.-f;
            std::array::from_fn(|k| g*g*g*a[k]+3.*g*g*f*p1[k]+3.*g*f*f*p2[k]+f*f*f*b[k])
        };
        let mut halvings = vec![0usize;points.len()];
        let mut i = 0;
        while i+1 < points.len() {
            let (p,q) = (points[i],points[i+1]);
            let (Some(tp),Some(tq)) = (tangents[i],tangents[i+1]) else { i += 1; continue };
            if halvings[i] >= MOST_HALVINGS { i += 1; continue }
            let (zp,zq) = (self.scaled(p.us),self.scaled(q.us));
            let mid = [0.5*(zp[0]+zq[0]),0.5*(zp[1]+zq[1])];
            let across = [-(zq[1]-zp[1]),zq[0]-zp[0]];
            let Some(m) = self.onto(mid,Some(across)).and_then(|z| self.read(self.unscaled(z))) else { i += 1; continue };
            if distance(cubic(p.x,tp,q.x,tq,0.5),m.x) <= 0.25*tol { i += 1; continue }
            let tm = unit(&m,sub(q.x,p.x));
            let n = halvings[i]+1;
            points.insert(i+1,m);
            tangents.insert(i+1,tm);
            halvings[i] = n;
            halvings.insert(i+1,n);
        }
        let Some(tangents) = tangents.into_iter().collect::<Option<Vec<V>>>() else { return (points,None) };
        let mut run = vec![0.];
        for w in points.windows(2) { run.push(run[run.len()-1]+distance(w[0].x,w[1].x)) }
        if run.windows(2).any(|w| !(w[1] > w[0])) { return (points,None) }
        let n = points.len();
        let mut knots = vec![run[0];4];
        for &t in &run[1..n-1] { knots.extend([t,t]) }
        knots.extend([run[n-1];4]);
        let mut poles = vec![points[0].x];
        for i in 0..n-1 {
            let h = run[i+1]-run[i];
            poles.push(add(points[i].x,scale(tangents[i],h/3.)));
            poles.push(sub(points[i+1].x,scale(tangents[i+1],h/3.)));
        }
        poles.push(points[n-1].x);
        let curve = crate::nurbs::BSpline::new(3,knots,poles).ok().map(|b| Curve::BSpline(std::sync::Arc::new(b)));
        (points,curve)
    }
}

impl Fold {
    /// Its points' chord lengths from its first: the laid curve's parameter at each.
    pub fn run(&self) -> Vec<f64> {
        let mut run = vec![0.];
        for w in self.points.windows(2) { run.push(run[run.len()-1]+distance(w[0].x,w[1].x)) }
        run
    }
}

/// **A wall's folds**, and whether they are proved to be all of them (`Folding::folds`): false
/// where the wall's surface or motion has no series, and the search sampled.
#[derive(Clone,Debug,Default)]
pub struct Folds { pub folds: Vec<Fold>,pub proved: bool }

/// The strip's side `k` at `a` in series (`Across::side`): the side's curve over the part of its
/// span the box reaches, carried on straight past either end at that end's rate, their hull.
fn side<C: Coef>(across: &Across,k: usize,a: S<C>) -> Option<S<C>> {
    let (cv,[s0,s1]) = &across.sides[k];
    let [lo,hi] = a.c[0].iv().bounds()?;
    let mut out: Option<S<C>> = None;
    let mut take = |x: S<C>| out = Some(match out { None => x,Some(o) => jets::hull(o,x) });
    let (l,h) = (lo.max(*s0),hi.min(*s1));
    if l <= h { take(jets::bspline_over(cv,a,[l,h],1)?) }
    for (end,from,to) in [(*s0,lo,hi.min(*s0)),(*s1,lo.max(*s1),hi)] {
        if from > to { continue }
        let (p,d) = cv.d1(end);
        let rate = if d[0].abs() > 0. { d[1]/d[0] } else { 0. };
        take(S::of(p[1])+(jets::held(a,from,to)-S::of(end)).scaled(rate));
    }
    out
}

/// **The fold's field over a wall** (`Folding::folds`, `zero_set::Field`): over the wall's square
/// `(u, z)`, `z` the roll scaled, the value `H` of the contact `a(u, z)` on the line
/// `t = t₀ + u (t₁ − t₀)` at the instant `s(z)` — with its gradient by the chain through the
/// contact, `∂a/∂t = −g_t/g_a`, `∂a/∂s = −g_s/g_a` — read in series of floats at a point and in
/// series of Taylor models over a cell (`bound`). The ends `t₀`, `t₁` none where the wall's run
/// across moves with the roll (past its numbers' rounding), or the wall has no series: then `F″`
/// over its terms (`Folding::value`), with no bound.
pub struct Field<'f,'a> { folding: &'f Folding<'a>,ends: Option<[f64;2]>,stretch: f64 }

impl<'f,'a> Field<'f,'a> {
    /// The field of `folding`'s wall.
    pub fn new(folding: &'f Folding<'a>) -> Field<'f,'a> {
        let [a,b] = folding.roll();
        let stretch = (STRETCH*(b-a).abs()).max(1.);
        let mut f = Field {folding,ends:None,stretch};
        let ends = |s: f64| -> Option<[f64;2]> { Some([folding.sheet.contact_seed([0.,s])?.1,folding.sheet.contact_seed([1.,s])?.1]) };
        if let (Some(e),Some(o)) = (ends(a),ends(b)) {
            // (the run's ends held over the roll, but for its numbers' rounding)
            let near = 1e-12*(e[1]-e[0]).abs();
            if (e[0]-o[0]).abs() <= near && (e[1]-o[1]).abs() <= near && e[1] != e[0] {
                f.ends = Some(e);
                if f.at([0.5,0.5]).is_none() { f.ends = None }
            }
        }
        f
    }

    /// Whether it is bounded (`zero_set::Field::bound`): the wall's run across held over the roll,
    /// and its surface and motion read in series.
    pub fn bounded(&self) -> bool { self.ends.is_some() }

    /// The contact's root at `z`, in floats.
    fn root(&self,z: Uv) -> Option<f64> {
        let us = self.folding.unscaled(z);
        let (a0,t) = self.folding.sheet.contact_seed(us)?;
        let w = Twist::body(self.folding.path.at(us[1]).ok()?);
        Some(self.folding.across.root(t,w.omega,w.v0,a0))
    }

    /// `t` and `s` at `z`.
    fn ts(&self,[t0,t1]: [f64;2],z: Uv) -> (f64,f64) { let [a,b] = self.folding.roll(); (t0+z[0]*(t1-t0),a+z[1]*(b-a)) }

    /// **`g`, `H` and their rates at `z`, in floats**: the series at the root there.
    fn read(&self,z: Uv) -> Option<(Tay<f64>,Tay<f64>)> {
        let (t,s) = self.ts(self.ends?,z);
        let a = self.root(z)?;
        self.folding.series(a,t,s)
    }

    /// `H` and its gradient in `(u, z)` at `z`, in floats.
    pub fn at(&self,z: Uv) -> Option<(f64,Uv)> {
        let ends = self.ends?;
        let (g,h) = self.read(z)?;
        let ga = g.d(0);
        if !(ga.abs() > 0.) { return None }
        let [a0,b0] = self.folding.roll();
        let du = (h.d(1)-h.d(0)*g.d(1)/ga)*(ends[1]-ends[0]);
        let dz = (h.d(2)-h.d(0)*g.d(2)/ga)*(b0-a0);
        Some((h.value(),[du,dz]))
    }

    /// **`H` and its gradient over `cell`, as Taylor models in the cell's coordinates** (`bound`):
    /// `t` and `s` the cell's first two coordinates `x`, `y`; the contact `a` the quadratic `q(x, y)`
    /// through the root at the cell's middle — its rates there, then Newton's step on the series in
    /// floats — and a reach `ρ` along the third coordinate `z`, `a = q + ρ z`, `ρ` four times what the
    /// step leaves unsolved at the cell's corners and its edges' middles. Read in series of models over that box, `g` and `H`;
    /// Newton's step on `z` — `−g(q) / (ρ g_a)` over the box inside `(−1, 1)` — proves one contact
    /// for each point of the cell, within the box; then `∂H/∂u = (H_t − H_a g_t / g_a)(t₁ − t₀)`,
    /// `∂H/∂z = (H_s − H_a g_s / g_a)(s₁ − s₀)`, each over the box. A reach too short is grown to
    /// twice the step's and the box read again, twice at the most; none where none is proved.
    pub fn modelled(&self,cell: crate::zero_set::Rect) -> Option<(Model,[Model;2])> {
        let ends = self.ends?;
        let [s0,s1] = self.folding.roll();
        let mid = [0.5*(cell[0][0]+cell[0][1]),0.5*(cell[1][0]+cell[1][1])];
        let half = [0.5*(cell[0][1]-cell[0][0]),0.5*(cell[1][1]-cell[1][0])];
        let (dt,ds_) = ((ends[1]-ends[0])*half[0],(s1-s0)*half[1]);
        let (tm,sm) = self.ts(ends,mid);
        // the contact as a quadratic in the cell's coordinates, in floats: the rates at the middle's
        // root, then Newton's step on `g`'s series there read along the cell's map
        // `(x, y) ↦ (q, t, s)` (`Tay::composed`) — its first two variables, the cell's
        let am = self.root(mid)?;
        let (g,_) = self.folding.series(am,tm,sm)?;
        let ga = g.d(0);
        if !(ga.abs() > 0.) { return None }
        let cellular = |k: usize,m: f64,h: f64| { let mut q = Tay::constant(m); q.c[1+k] = h; q };
        let (tx,sy) = (cellular(0,tm,dt),cellular(1,sm,ds_));
        let mut q: Tay<f64> = cellular(0,am,-g.d(1)/ga*dt);
        q.c[2] = -g.d(2)/ga*ds_;
        let step = g.composed([q-Tay::constant(am),tx-Tay::constant(tm),sy-Tay::constant(sm)]);
        for i in 0..10 { q.c[i] -= step.c[i]/ga }
        for c in &mut q.c[10..] { *c = 0. }
        // (what the step leaves, at the cell's corners and its edges' middles: `g`'s series is a
        // derivative's, good to the second order, so its own cubic is no measure of it)
        let mut left = 0f64;
        for p in [[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.]] {
            let a = q.c[0]+q.c[1]*p[0]+q.c[2]*p[1]+q.c[4]*p[0]*p[0]+q.c[5]*p[0]*p[1]+q.c[7]*p[1]*p[1];
            let w = Twist::body(self.folding.path.at(sm+ds_*p[1]).ok()?);
            left = left.max(self.folding.across.g_at(a,tm+dt*p[0],w.omega,w.v0).abs());
        }
        let mut reach = up((4.*left/ga.abs()).max(4.*f64::EPSILON*am.abs()));
        // (a quadratic in (x, y) by `MONOMIALS`' order: 1, x, y, x², xy, y² at 0, 1, 2, 4, 5, 7)
        let t = Model::var(0,tm,dt);
        let s = Model::var(1,sm,ds_);
        for _ in 0..3 {
            let mut a = Model::constant(q.c[0]);
            (a.c[1],a.c[2],a.c[3],a.c[4],a.c[5],a.c[7]) = (q.c[1],q.c[2],reach,q.c[4],q.c[5],q.c[7]);
            let (g,h) = self.folding.series(a,t,s)?;
            let gaa = g.d(0).range();
            if gaa.has_zero() { return None }
            let n = -(unreached(g.value()).range()/gaa);
            if !(n.lo() > -reach && n.hi() < reach) {
                let further = up(2.*n.mag());
                if !(further > reach && further.is_finite()) { return None }
                reach = further;
                continue
            }
            let ga = g.d(0);
            let du = (h.d(1)-h.d(0)*g.d(1)/ga).times(ends[1]-ends[0]);
            let dz = (h.d(2)-h.d(0)*g.d(2)/ga).times(s1-s0);
            return Some((h.value(),[du,dz]))
        }
        None
    }
}

/// `m` where the third coordinate is nought: its terms in `z` dropped.
fn unreached(m: Model) -> Model { let mut m = m; for k in [3,6,8,9] { m.c[k] = 0. } m }

/// `x` grown outward past its own rounding.
fn up(x: f64) -> f64 { x*(1.+4.*f64::EPSILON)+f64::MIN_POSITIVE }

impl crate::zero_set::Field for Field<'_,'_> {
    type At = ();
    fn least(&self,z: Uv) -> Option<crate::zero_set::Value<()>> {
        if self.ends.is_none() {
            return self.folding.value(z).map(|f| crate::zero_set::Value {f,grad:None,at:()})
        }
        let (f,grad) = self.at(z)?;
        Some(crate::zero_set::Value {f,grad:Some(grad),at:()})
    }
    fn along(&self,z: Uv,_: &()) -> Option<crate::zero_set::Value<()>> { self.least(z) }
    /// The square, its roll stretched by `STRETCH` the roll's width (no less than the way across).
    fn surface(&self,z: Uv) -> (V,V,V) { ([z[0],self.stretch*z[1],0.],[1.,0.,0.],[0.,self.stretch,0.]) }
    // The continuation stretch oversamples roll. Taylor boxes contract faster
    // when split at comparable widths in across and actual roll.
    fn split_scale(&self) -> Uv { if self.bounded() { [STRETCH,1.] } else { [1.,1.] } }
    /// **`H` and its gradient over `cell`**: the ranges of `modelled`'s models.
    fn bound(&self,cell: crate::zero_set::Rect) -> Option<crate::zero_set::Bound> {
        let (h,[du,dz]) = self.modelled(cell)?;
        Some(crate::zero_set::Bound {value:h.range(),grad:Some([du.range(),dz.range()])})
    }
}
