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
//! **Found** (`Folding::folds`): `F″`'s sign read on a grid over the wall, every grid edge where it
//! changes closed on by bisection to a seed, and each seed's curve traced both ways by continuation
//! (a step along the curve's tangent, then Newton's method back onto it across the step) until it
//! leaves the wall, where it is landed on the wall's edge, or comes back round to where it began.
//! A seed on a curve traced already is not traced again. Each curve is laid as a C¹ cubic through
//! its points posed (`Fold::curve`), each span halved at the fold's own point midway while the
//! cubic stands off it by more than a quarter of the tolerance — its image on the wall the points'
//! `(u, s)`.
use crate::family::{Across,Sheet};
use crate::geom::{Curve,Uv};
use crate::trajectory::{Trajectory,Twist};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};
use super::closed::Unbuilt;

type V = [f64;3];

/// How many lines across, and along the roll for every unit of its width, `F″`'s sign is read on.
const GRID: [usize;2] = [16,64];
/// What `F″`, divided by the size of its terms, is read as nought within: a fold point solved.
pub const SOLVED: f64 = 1e-12;
/// The most steps a fold is traced by each way.
const MOST_STEPS: usize = 4096;
/// The longest step along a fold, as a part of the wall's (scaled) width.
const LONGEST: f64 = 1./32.;
/// The shortest step before the trace gives up.
const SHORTEST: f64 = 1e-9;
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
        let (a0,t) = self.sheet.contact_at(us)?;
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

    /// **Newton's method onto the fold from `z`**, each step along `F″`'s gradient (the least
    /// step), or along `along` alone where given — a point held to a line. None where it does not
    /// settle within `SOLVED`.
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

    /// **The fold traced from `z` along `way`** until it leaves the unit square — landed on its
    /// edge — or comes back within a step of `start`: its points after `z`, and whether it closed.
    fn traced(&self,z: Uv,way: Uv,start: Uv) -> (Vec<Uv>,bool) {
        let inside = |p: Uv| (0. ..=1.).contains(&p[0]) && (0. ..=1.).contains(&p[1]);
        let mut out = Vec::new();
        let (mut at,mut heading) = (z,way);
        let mut h = LONGEST/4.;
        for _ in 0..MOST_STEPS {
            let Some(t) = self.tangent(at,heading) else { break };
            let guess = [at[0]+h*t[0],at[1]+h*t[1]];
            // (Newton's method held to the line through the guess square to the tangent)
            let next = self.onto(guess,Some([-t[1],t[0]]));
            let ok = next.filter(|n| {
                let d = [n[0]-at[0],n[1]-at[1]];
                let l = d[0].hypot(d[1]);
                l <= 2.*h && d[0]*t[0]+d[1]*t[1] > 0.5*l && self.tangent(*n,t).is_some_and(|tn| tn[0]*t[0]+tn[1]*t[1] > 0.9)
            });
            let Some(n) = ok else {
                h *= 0.5;
                if h < SHORTEST { break }
                continue
            };
            if !inside(n) {
                // (landed on the square's edge it crosses: the edge's coordinate held there)
                if let Some(e) = self.landed(at,n) { out.push(e) }
                return (out,false)
            }
            if out.len() > 3 && distance2(n,start) < h*h { return (out,true) }
            out.push(n);
            heading = t;
            at = n;
            h = (1.5*h).min(LONGEST);
        }
        (out,false)
    }

    /// Where the fold between `a`, inside the unit square, and `b`, outside it, crosses its edge:
    /// the edge's coordinate held, Newton's method along it from the chord's crossing.
    fn landed(&self,a: Uv,b: Uv) -> Option<Uv> {
        let mut f = 1f64;
        let mut edge = None;
        for k in 0..2 {
            for bound in [0.,1.] {
                if (b[k]-bound)*(a[k]-bound) < 0. {
                    let x = (bound-a[k])/(b[k]-a[k]);
                    if x < f { f = x; edge = Some((k,bound)) }
                }
            }
        }
        let (k,bound) = edge?;
        let mut p = [a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])];
        p[k] = bound;
        let along = if k == 0 { [0.,1.] } else { [1.,0.] };
        let z = self.onto(p,Some(along))?;
        ((0. ..=1.).contains(&z[1-k])).then_some(z)
    }

    /// **The wall's folds** (see the module), each laid within `tol`.
    pub fn folds(&self,tol: f64) -> Result<Vec<Fold>,Unbuilt> {
        let [nu,per] = GRID;
        let [a,b] = self.roll();
        let ns = ((per as f64*(b-a).abs()).ceil() as usize).max(8);
        let at = |i: usize,j: usize| -> Uv { [i as f64/nu as f64,j as f64/ns as f64] };
        let values: Vec<Vec<Option<f64>>> = (0..=ns).map(|j| (0..=nu).map(|i| self.value(at(i,j))).collect()).collect();
        // (each grid edge where the sign changes, closed on by bisection)
        let mut seeds: Vec<Uv> = Vec::new();
        let mut edge = |p: Uv,q: Uv,vp: f64,vq: f64| {
            if (vp < 0.) == (vq < 0.) { return }
            let (mut lo,mut hi,mut vlo) = (p,q,vp);
            for _ in 0..60 {
                let m = [0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])];
                let Some(vm) = self.value(m) else { return };
                if (vm < 0.) == (vlo < 0.) { lo = m; vlo = vm } else { hi = m }
            }
            seeds.push([0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])]);
        };
        for j in 0..=ns {
            for i in 0..=nu {
                let Some(v) = values[j][i] else { continue };
                if i < nu { if let Some(w) = values[j][i+1] { edge(at(i,j),at(i+1,j),v,w) } }
                if j < ns { if let Some(w) = values[j+1][i] { edge(at(i,j),at(i,j+1),v,w) } }
            }
        }
        let mut out: Vec<Fold> = Vec::new();
        let mut traced: Vec<Vec<Uv>> = Vec::new();
        let cell = 1./(nu.max(ns) as f64);
        for seed in seeds {
            // (a seed on a fold traced already is that fold)
            if traced.iter().any(|c| near_polyline(c,seed,0.5*cell)) { continue }
            let Some(z) = self.onto(seed,None) else {
                return Err(Unbuilt::failed(format!("fold: a wall's fold not solved from its seed at {:?}",self.unscaled(seed))))
            };
            let Some(t) = self.tangent(z,[1.,0.]) else { continue };
            let (ahead,closed) = self.traced(z,t,z);
            let points: Vec<Uv> = if closed { std::iter::once(z).chain(ahead).collect() } else {
                let (behind,_) = self.traced(z,[-t[0],-t[1]],z);
                behind.into_iter().rev().chain(std::iter::once(z)).chain(ahead).collect()
            };
            if points.len() < 2 { continue }
            traced.push(points.clone());
            let read: Vec<Point> = points.iter().map(|&z| self.read(self.unscaled(z))).collect::<Option<_>>()
                .ok_or_else(|| Unbuilt::failed("fold: a fold's point not read"))?;
            let (points,curve) = self.laid(read,closed,tol);
            out.push(Fold {points,closed,curve});
        }
        Ok(out)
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

fn distance2(a: Uv,b: Uv) -> f64 { (a[0]-b[0]).powi(2)+(a[1]-b[1]).powi(2) }

/// Whether `p` lies within `reach` of the polyline `c`.
fn near_polyline(c: &[Uv],p: Uv,reach: f64) -> bool {
    c.windows(2).any(|w| {
        let d = [w[1][0]-w[0][0],w[1][1]-w[0][1]];
        let l = d[0]*d[0]+d[1]*d[1];
        let f = if l > 0. { (((p[0]-w[0][0])*d[0]+(p[1]-w[0][1])*d[1])/l).clamp(0.,1.) } else { 0. };
        distance2([w[0][0]+f*d[0],w[0][1]+f*d[1]],p) <= reach*reach
    }) || c.first().is_some_and(|&q| distance2(q,p) <= reach*reach)
}
