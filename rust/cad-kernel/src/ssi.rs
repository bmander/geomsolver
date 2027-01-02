//! Where two surfaces meet, in closed form where it has one: two planes in a line; surfaces of
//! revolution about one axis (a plane square to it, a cylinder, a cone, a sphere centred on it, a
//! torus, a spline turned) in circles, found where their meridians cross in one half-plane; a plane and a cylinder
//! in lines or an ellipse; a plane and a sphere in a circle; parallel cylinders in lines; any two
//! whose least distance has a closed form, clear of one another or resting on one another at a
//! point alone, in no curve (`apart`); a spline extruded and a plane or a cylinder running its way
//! in lines, and a cone about a line its way in the spline carried onto the cone (`extruded`). The
//! rest is left to be traced (`Ssi::Traced`) from seeds, and between analytic surfaces a curve no
//! seed reaches is searched for (`unseen`).
use crate::plane_parallel::PlaneParallel;
use crate::util::part;
use super::tolerant::Tol;
use crate::{KernelError,Kind,Witness};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Carry,Curve,Frame,Rigid,Surface,V};
use super::enclose::curvature_bound;
use super::plane2;
use crate::util::interval::{Iv,Jet};
use crate::util::space::{add,cross,distance,dot,norm,scale,segment_distance,sub,unit};

/// A spline turned about an axis is fitted piece by piece where it comes within this part of its
/// hull's length of the axis: there the carried curve turns as sharply as the spline is near it.
const NEAR_AXIS: f64 = 1e-3;

/// **The lean (sine) past which two surfaces are not one** anywhere their region is wider than a
/// thousand tolerances, which `same` has read.
const LEAN_APART: f64 = 1e-3;

/// A point of a turned surface stands on one side of a revolved one where its gap from it is past
/// this part of their size.
const SIDE: f64 = 1e-7;

/// The margin past a screwed sheet's stretch every turn of a root is read to, as a part of the
/// stretch (and of the sheet's `v`, which runs over the unit).
const TURN_MARGIN: f64 = 1e-2;

/// The margin past a screwed line's sheet a meeting traced across it is run to, as a part of the
/// line (the sheet's `u`, which runs over the unit): enough for the edges at its sides to cross the
/// meeting clear of its ends.
const RULING_MARGIN: f64 = 1e-2;

/// Two roots of a cone's meeting with a line's sheet within this of each other in the sheet's `v`
/// (absolute, in that parameter, which runs over the unit) are one.
const V_HAIR: f64 = 1e-4;

/// A cone's circle is stepped as if its radius were never under this part of the size.
const CHORD_LEAST: f64 = 1e-3;

/// The pad about a double root of a helix's meeting a lone crossing is read in (absolute, in the
/// helix's parameter): at most this, or a step.
const DOUBLE_ROOT_PAD: f64 = 1e-3;

/// A double root's bracket narrowed to this part of where it stands (two roundings).
const DOUBLE_ROOT: f64 = 4e-16;

/// Two angles at which a circle's branches meet within this of each other (radians) are one.
const ANGLE_HAIR: f64 = 1e-6;

/// How many roundings of a conic's coefficients its misfit is read as at least.
const ROUNDINGS: f64 = 1e3;

/// Two surfaces' derivatives are differenced over this part of their finer feature at the point
/// (`difference_step`), the feature read as no larger than `part::FEATURE_MOST` and the step as no
/// less than `DIFFERENCE_LEAST`.
const DIFFERENCE_PART: f64 = 1e-4;

/// The least step two surfaces' derivatives are differenced over (absolute, mm).
const DIFFERENCE_LEAST: f64 = 1e-9;

/// A march's first step is never under this part of its box's diagonal.
const LEAST_STEP: f64 = 1e-4;

/// A step over which the sine two surfaces meet at falls to under this part of itself has it falling.
const FALLING: f64 = 0.98;

/// A march halves a step that does not land, or turns too sharply, no shorter than this part of its
/// first.
const SHORTEST: f64 = 1e-4;

/// How many steps a march beginning in the shallows beside a known touch walks out of them in
/// (`trace_landing`): each a ninety-sixth of a radius, across a band under a radius wide.
const WALKED_MOST: usize = 4096;

/// A regular meeting carries each step on by at least this part of its length.
const CARRIED: f64 = 1e-3;

/// The most points a stretch is sampled at.
const MOST_POINTS: f64 = 1e6;

/// What two surfaces share.
#[derive(Clone,Debug,PartialEq)]
pub enum Ssi {
    /// Whole curves (a line unbounded, a circle or an ellipse closed), possibly none.
    Curves(Vec<Curve>),
    /// The two are one surface.
    Same,
    /// No closed form here: the curve must be traced.
    Traced,
}

/// A meridian: a surface of revolution's section in the half-plane `ρ ≥ 0` of its axis, in
/// `(ρ, z)` with `z` measured along the shared axis from a shared origin.
#[derive(Clone,Debug)]
pub(super) enum Meridian {
    /// `z := h`: a plane square to the axis.
    Level(f64),
    /// The ray from `p` along the unit `d` (`d[1] > 0` or a vertical line `ρ = r`), both ways.
    Line { p: [f64;2],d: [f64;2] },
    /// A circle about `c` of radius `r`.
    Circle { c: [f64;2],r: f64 },
    /// A curve turned about the axis — a B-spline, or a turned contact's meridian (#780 C3) — over
    /// its domain, and the point and direction that axis runs through.
    Curve(Curve,[f64;2],V,V),
}

impl Meridian {
    /// A signed distance in `(ρ, z)` whose zero set is this meridian (not a spline's).
    fn implicit(&self,[r,z]: [f64;2]) -> f64 {
        match *self {
            Meridian::Level(h) => z-h,
            Meridian::Line {p,d} => (r-p[0])*d[1]-(z-p[1])*d[0],
            Meridian::Circle {c,r: rad} => (r-c[0]).dhypot(z-c[1])-rad,
            Meridian::Curve(..) => unreachable!("a curve meridian has no closed-form distance"),
        }
    }
    /// The gradient of `implicit` in `(ρ, z)`.
    fn gradient(&self,[r,z]: [f64;2]) -> [f64;2] {
        match *self {
            Meridian::Level(_) => [0.,1.],
            Meridian::Line {d,..} => [d[1],-d[0]],
            Meridian::Circle {c,..} => {
                let (x,y) = (r-c[0],z-c[1]);
                let l = x.dhypot(y);
                if l > 0. { [x/l,y/l] } else { [1.,0.] }
            }
            Meridian::Curve(..) => unreachable!("a curve meridian has no closed-form distance"),
        }
    }
}

/// A spline meridian's point at `t` in `(ρ, z)` about the axis through `o` along the unit `z`.
fn rz_at(s: &Curve,o: V,z: V,t: f64) -> [f64;2] {
    let q = sub(s.point(t),o);
    let h = dot(q,z);
    [norm(sub(q,scale(z,h))),h]
}

/// A spline meridian's point at `t` in `(ρ, z)` (`rz_at`, read off its first derivative's
/// evaluation) and how fast `ρ` and `z` run there.
fn rz_jet(s: &Curve,o: V,z: V,t: f64) -> ([f64;2],[f64;2]) {
    let (p,d) = s.d1(t);
    let q = sub(p,o);
    let h = dot(q,z);
    let across = sub(q,scale(z,h));
    let r = norm(across);
    ([r,h],[if r > 0. { dot(across,d)/r } else { 0. },dot(d,z)])
}

/// Where a spline meridian crosses or touches another (not a spline), in `(ρ, z)`: the other's
/// distance along it, its roots and touches found by `spline_roots`.
fn spline_cross(s: &Curve,dom: [f64;2],o: V,z: V,other: &Meridian,tol: Tol) -> Vec<[f64;2]> {
    let rz = |t: f64| rz_at(s,o,z,t);
    let at = |t: f64| { let [r,h] = rz(t); [r,h,0.] };
    // the distance's rate along the spline: the gradient in (ρ, z) against how fast ρ and z run
    let rate = |t: f64| { let (q,dq) = rz_jet(s,o,z,t); let g = other.gradient(q); g[0]*dq[0]+g[1]*dq[1] };
    spline_roots(s,dom,&|t| other.implicit(rz(t)),&rate,&at,tol).into_iter().map(rz).collect()
}

/// **Where two spline meridians cross or touch, in `(ρ, z)`** (#735 A2's coaxial surfaces of
/// revolution, both meridians splines: two hyperboloids a swept tool's edges turn into): the first
/// read against the second's signed distance, its point's offset from the second's nearest along
/// the second's normal there (`spline_roots`, as `spline_cross` reads a line or a circle), each
/// root held to lie within `tol` of the second. `None` where the two run together over a stretch
/// (no finite set of circles): left to be traced.
fn spline_spline((a,da): (&Curve,[f64;2]),(b,db): (&Curve,[f64;2]),o: V,z: V,tol: Tol) -> Option<Vec<[f64;2]>> {
    let [b0,b1] = db;
    let seeds: Vec<(f64,[f64;2])> = spline_samples(b,db).into_iter().map(|u| (u,rz_at(b,o,z,u))).collect();
    // the second's nearest point to `p` (from its nearest sample, by Newton on (B − p)·B', held to
    // its domain, to a step its rounding allows), and its unit normal there
    let nearest = |p: [f64;2]| -> ([f64;2],[f64;2]) {
        let d2 = |q: [f64;2]| (q[0]-p[0])*(q[0]-p[0])+(q[1]-p[1])*(q[1]-p[1]);
        let mut u = seeds.iter().min_by(|x,y| d2(x.1).total_cmp(&d2(y.1))).map_or(b0,|s| s.0);
        for _ in 0..30 {
            let (q,dq) = rz_jet(b,o,z,u);
            let h = dq[0]*dq[0]+dq[1]*dq[1];
            if !(h > 0.) { break }
            let next = (u-((q[0]-p[0])*dq[0]+(q[1]-p[1])*dq[1])/h).clamp(b0,b1);
            if (next-u).abs() <= part::ROUNDED*(b1-b0) { u = next; break }
            u = next;
        }
        let (q,dq) = rz_jet(b,o,z,u);
        let l = dq[0].dhypot(dq[1]).max(part::NOUGHT);
        (q,[dq[1]/l,-dq[0]/l])
    };
    let g = |t: f64| { let p = rz_at(a,o,z,t); let (q,n) = nearest(p); (p[0]-q[0])*n[0]+(p[1]-q[1])*n[1] };
    let dg = |t: f64| { let (p,dp) = rz_jet(a,o,z,t); let (_,n) = nearest(p); n[0]*dp[0]+n[1]*dp[1] };
    let ts = spline_samples(a,da);
    let gs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
    // running together over a stretch: three samples in a row on the second
    if gs.windows(3).any(|w| w.iter().all(|x| x.abs() <= tol.length())) { return None }
    let at = |t: f64| { let [r,h] = rz_at(a,o,z,t); [r,h,0.] };
    Some(roots_among(da,&ts,&gs,&g,&dg,&at,tol).into_iter().map(|t| rz_at(a,o,z,t))
        .filter(|&p| { let (q,_) = nearest(p); (p[0]-q[0]).dhypot(p[1]-q[1]) <= tol.length() }).collect())
}

/// The parameters at which `g` along the spline `s`, its rate `dg`, comes to zero within `tol`
/// (`util::roots::sampled_roots`: a crossing, or a touch where `dg` turns): one each where `at`
/// puts them within `tol` of each other.
fn spline_roots(s: &Curve,dom: [f64;2],g: &dyn Fn(f64) -> f64,dg: &dyn Fn(f64) -> f64,at: &dyn Fn(f64) -> V,tol: Tol) -> Vec<f64> {
    let ts = spline_samples(s,dom);
    let gs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
    roots_among(dom,&ts,&gs,g,dg,at,tol)
}

/// `spline_roots` from `g` read already at the spline's samples `ts` (`gs`).
fn roots_among([a,b]: [f64;2],ts: &[f64],gs: &[f64],g: &dyn Fn(f64) -> f64,dg: &dyn Fn(f64) -> f64,
    at: &dyn Fn(f64) -> V,tol: Tol) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::new();
    for r in crate::util::roots::sampled_roots(g,dg,ts,gs,tol.length(),part::SETTLED*(b-a)) {
        if !out.iter().any(|&u| distance(at(u),at(r.at)) <= tol.length()) { out.push(r.at) }
    }
    out
}

/// Where a spline's crossings are looked for: 32 steps a knot span, both ends included.
fn spline_samples(s: &Curve,[a,b]: [f64;2]) -> Vec<f64> {
    let mut cuts = vec![a];
    cuts.extend(s.breaks([a,b]));
    cuts.push(b);
    let mut ts: Vec<f64> = Vec::new();
    for w in cuts.windows(2) { for j in 0..32 { ts.push(w[0]+(w[1]-w[0])*j as f64/32.); } }
    ts.push(b);
    ts
}

/// **A spline extruded along `f.z` and a surface the same all along that way** (#644: a tooth
/// space's prism cut from a turned blank): a plane along it or a cylinder about a line along it
/// meets the spline's face in the lines along it through where the spline crosses that surface,
/// exactly; a cone about a line along it, in the spline carried along it onto the cone (`lifted`).
/// Traced instead — None — for any other surface, a cone's curve that will not be written so, and
/// wherever the two may touch, which the trace and the Boolean read (a tool's side in the pocket
/// it cut, along the pocket's wall): a meeting at under `SHALLOW`, or the distance along the
/// spline turning between two samples within `tol` of zero or past it (two crossings the samples
/// alone would read as none). (Traced, a straight meeting took a step as short as the
/// spline's sharpest turn anywhere allows, thousands of them, and was fitted through a thousand.)
fn extruded(f: &Frame,c: &Curve,s: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let Curve::BSpline(sp) = c else { return None };
    let g = s.frame();
    let along = norm(cross(f.z,g.z)) <= part::PARALLEL;
    // the sine of the angle the two meet at, at the spline's `t` carried to `p`
    let steep = |t: f64,p: V| norm(cross(unit(cross(sp.d1(t).1,f.z)),unit(s.gradient(p)))) >= SHALLOW;
    match *s {
        Surface::Plane(_) if dot(f.z,g.z).abs() <= part::PARALLEL => {}
        Surface::Cylinder(..) if along => {}
        Surface::Cone(_,r,a) if along => return lifted(sp,g,r,a,tol,&steep).map(|q| vec![q]),
        _ => return None,
    }
    // (a plane's and a cylinder's signed distance is the same all along the extrusion), and where
    // it turns between two samples
    let gap = |t: f64| s.implicit(sp.point(t));
    let rate = |t: f64| { let (p,d) = sp.d1(t); dot(s.gradient(p),d) };
    let [t0,t1] = sp.domain();
    for w in spline_samples(c,sp.domain()).windows(2) {
        let (r0,r1) = (rate(w[0]),rate(w[1]));
        if (r0 < 0.) == (r1 < 0.) { continue }
        let x = crate::util::roots::bracketed_root(|t| Some(rate(t)),w[0],r0,w[1],r1,part::SETTLED*(t1-t0));
        let g = gap(x);
        if g.abs() <= tol.length() || g*gap(w[0]) <= 0. && g*gap(w[1]) <= 0. { return None }
    }
    let roots = spline_roots(c,sp.domain(),&gap,&rate,&|t| sp.point(t),tol);
    roots.iter().all(|&t| steep(t,sp.point(t)))
        .then(|| roots.into_iter().map(|t| Curve::Line {p:sp.point(t),d:f.z}).collect())
}

/// A cubic spline carried along the axis of the cone `g`, `r`, `α` onto it: each of its points to
/// the cone's height at its radius, read in `ρ ≥ 0` as a meridian's crossings are. Written as a
/// quintic over the spline's own parameter on its own knots, each twice more — which hold the
/// spline itself exactly, so only the height is fitted, and as the sixth power of a span (a cubic
/// took five times the poles) — a span halved wherever the carried curve strays from it farther
/// than a quarter of `tol` at a quarter point (as a traced curve is fitted, `fitted`). None for a
/// spline not polynomial cubic, a cone nearly a cylinder, a spline coming near the axis, the two
/// meeting anywhere at an angle not `steep`, or past 4096 spans.
fn lifted(sp: &super::nurbs::BSpline,g: &Frame,r: f64,a: f64,tol: Tol,steep: &dyn Fn(f64,V) -> bool)
    -> Option<Curve> {
    let (sa,ca) = a.dsin_cos();
    if sp.degree != 3 || sp.weights.is_some() || !(sa.abs() > part::ALIGNED) { return None }
    let radius = |t: f64| { let w = sub(sp.point(t),g.o); norm(sub(w,scale(g.z,dot(w,g.z)))) };
    let q = |t: f64| {
        let (x,rho) = (sp.point(t),radius(t));
        add(x,scale(g.z,(rho-r)*ca/sa-dot(sub(x,g.o),g.z)))
    };
    // the spline's knots each twice more, so a quintic on them holds the cubic as it joins
    let mut knots: Vec<f64> = super::nurbs::distinct(&sp.knots).into_iter()
        .flat_map(|(k,n)| std::iter::repeat_n(k,n+2)).collect();
    for _ in 0..24 {
        let fit = super::nurbs::interpolate_on(&q,5,knots.clone())?;
        let breaks = super::nurbs::distinct(&knots);
        let spans: Vec<[f64;2]> = breaks.windows(2).map(|w| [w[0].0,w[1].0]).collect();
        let mut halves = Vec::new();
        for &[t0,t1] in &spans {
            let quarters = [0.25,0.5,0.75].map(|s| t0+(t1-t0)*s);
            // near the axis the carried curve turns as sharply as the spline is near it
            if quarters.iter().any(|&t| radius(t) <= NEAR_AXIS*sp.hull_length() || !steep(t,q(t))) {
                return None
            }
            if quarters.iter().any(|&t| distance(fit.point(t),q(t)) > tol.fit()) { halves.push((t0+t1)/2.); }
        }
        if halves.is_empty() { return Some(Curve::BSpline(std::sync::Arc::new(fit))) }
        if spans.len()+halves.len() > 4096 { return None }
        knots.extend(halves);
        knots.sort_by(f64::total_cmp);
    }
    None
}

/// A surface's meridian about the axis through `o` along the unit `z`, where it is a surface of
/// revolution about that axis (to `tol`).
pub(super) fn meridian(s: &Surface,o: V,z: V,tol: Tol) -> Option<Meridian> {
    let f = s.frame();
    let height = |p: V| dot(sub(p,o),z);
    let on_axis = |p: V| norm(cross(sub(p,o),z)) <= tol.length();
    let aligned = norm(cross(f.z,z)) <= part::PARALLEL;
    let sign = dot(f.z,z).signum();
    match *s {
        Surface::Plane(_) => aligned.then(|| Meridian::Level(height(f.o))),
        Surface::Sphere(_,r) => on_axis(f.o).then(|| Meridian::Circle {c:[0.,height(f.o)],r}),
        _ if !(aligned && on_axis(f.o)) => None,
        Surface::Cylinder(_,r) => Some(Meridian::Line {p:[r,height(f.o)],d:[0.,1.]}),
        Surface::Cone(_,r,a) => {
            // (r + v sin α, v cos α) in the cone's own (ρ, z); its z may run against the axis
            Some(Meridian::Line {p:[r,height(f.o)],d:[a.dsin(),a.dcos()*sign]})
        }
        Surface::Torus(_,big,r) => Some(Meridian::Circle {c:[big,height(f.o)],r}),
        Surface::Revolution(_,ref c) => match &**c {
            Curve::BSpline(b) => Some(Meridian::Curve((**c).clone(),b.domain(),o,z)),
            Curve::Defined(d) if let Some(t) = d.of::<crate::turned::Turned>() && !t.posed => Some(Meridian::Curve((**c).clone(),t.span,o,z)),
            Curve::Defined(d) if let Some(p) = d.of::<PlaneParallel>() => Some(Meridian::Curve((**c).clone(),p.span,o,z)),
            _ => None,
        },
        Surface::Affine(..) | Surface::Extrusion(..) | Surface::Defined(..) | Surface::BSpline(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

/// Where two meridians cross in `ρ ≥ −tol`, as `(ρ, z)`; `None` where they coincide.
fn cross2(a: Meridian,b: Meridian,tol: Tol) -> Option<Vec<[f64;2]>> {
    use Meridian::*;
    let carrier = |m: Meridian| match m {
        Level(h) => plane2::Carrier::Line {p:[0.,h],d:[1.,0.]},
        Line {p,d} => plane2::Carrier::Line {p,d},
        Circle {c,r} => plane2::Carrier::Circle {c,r},
        Curve(..) => unreachable!("a curve meridian is crossed by `spline_cross`"),
    };
    // a level is the line the crossing is read along
    let (a,b) = if matches!(b,Level(_)) && !matches!(a,Level(_)) { (b,a) } else { (a,b) };
    let pts = plane2::meet(carrier(a),carrier(b),plane2::Touch::Gap(tol.length()));
    pts.map(|pts| pts.into_iter().filter(|q| q[0] >= -tol.length()).collect())
}

/// **The spline a sheet sweeps straight along `z`**: where the net is one straight span one way (its
/// degree 1, two poles, unweighted), each pair of poles that way the same step along `z`, the row
/// of poles the other way at its start, as a curve over that parameter. `None` for any other net.
fn swept_profile(n: &super::nurbs::Net,z: V) -> Option<super::nurbs::BSpline> {
    if n.weights.is_some() { return None }
    let along = |d: V| norm(cross(d,z)) <= part::PARALLEL*norm(d).max(part::NOUGHT) && norm(d) > 0.;
    if n.dv == 1 && n.poles[0].len() == 2 {
        let step = sub(n.poles[0][1],n.poles[0][0]);
        if along(step) && n.poles.iter().all(|r| norm(sub(sub(r[1],r[0]),step)) <= part::ROUNDED*(1.+norm(step))) {
            return super::nurbs::BSpline::new(n.du,n.uknots.clone(),n.poles.iter().map(|r| r[0]).collect()).ok()
        }
    }
    if n.du == 1 && n.poles.len() == 2 {
        let step = sub(n.poles[1][0],n.poles[0][0]);
        if along(step) && n.poles[0].iter().zip(&n.poles[1]).all(|(a,b)| norm(sub(sub(*b,*a),step)) <= part::ROUNDED*(1.+norm(step))) {
            return super::nurbs::BSpline::new(n.dv,n.vknots.clone(),n.poles[0].clone()).ok()
        }
    }
    None
}

/// **Whether two sheets swept straight along one way sweep one curve** (#1936): a wall is then one
/// surface however long each sheet of it is, as two extrusions of the curve are, where `one_net` reads
/// two lengths of it as two nets. A spline's flank on its shaft and in its hub, each as long as its part.
fn one_sweep(m: &super::nurbs::Net,n: &super::nurbs::Net,tol: Tol) -> bool {
    let way = |n: &super::nurbs::Net| {
        let last = |k: usize| n.poles[k].last().map_or([0.;3],|&p| p);
        let way = if n.dv == 1 && n.poles[0].len() == 2 { sub(last(0),n.poles[0][0]) }
            else if n.du == 1 && n.poles.len() == 2 { sub(n.poles[1][0],n.poles[0][0]) } else { return None };
        (norm(way) > 0.).then(|| unit(way))
    };
    let Some(z) = way(m) else { return false };
    let (Some(a),Some(b)) = (swept_profile(m,z),swept_profile(n,z)) else { return false };
    let spline = |c| Curve::BSpline(std::sync::Arc::new(c));
    same_curve(&spline(a),&spline(b),tol,&|p| sub(p,scale(z,dot(p,z))))
}

/// **The one wall `members` are lengths of** (`one_sweep`): the straight-swept sheet `rep`, one of them,
/// carried on along its sweep as far as any of them reaches, so a meeting of the wall, asked of `rep`
/// for them all, is found wherever one of them has it (#1979: a plane past the first length's end, met
/// by another, was found to meet neither). `None` where `rep` reaches as far itself, or is no such sheet.
pub(crate) fn whole_wall(rep: &Surface,members: &[&Surface]) -> Option<Surface> {
    let Surface::BSpline(frame,net) = rep else { return None };
    let k = if net.dv == 1 && net.poles[0].len() == 2 { 1 } else if net.du == 1 && net.poles.len() == 2 { 0 } else { return None };
    let step = sub(if k == 1 { net.poles[0][1] } else { net.poles[1][0] },net.poles[0][0]);
    let long = norm(step);
    if !(long > 0.) { return None }
    let z = scale(step,1./long);
    swept_profile(net,z)?;
    let span = |n: &super::nurbs::Net| n.poles.iter().flatten().map(|&p| dot(p,z)).fold([f64::INFINITY,f64::NEG_INFINITY],|s,h| [s[0].min(h),s[1].max(h)]);
    let own = span(net);
    let all = members.iter().filter_map(|m| match m { Surface::BSpline(_,n) => Some(span(n)),_ => None })
        .fold(own,|s,t| [s[0].min(t[0]),s[1].max(t[1])]);
    let [[a,b],[c,d]] = net.domain();
    let pace = if k == 1 { d-c } else { b-a }/long;
    let mut out = (**net).clone();
    // (the profile's own rise along the sweep added, so each of its points reaches as far)
    let rise = own[1]-own[0]-long;
    for (high,by) in [(false,own[0]-all[0]),(true,all[1]-own[1])] {
        if by > part::ROUNDED*(1.+long) { out = out.extended(k,high,(by+rise)*pace)? }
    }
    // (one span still, its ends' poles: what a plane's cut of it is read by, `plane_sheet`)
    let (x,y) = (out.domain(),&out.poles);
    let (out_u,out_v) = ([x[0][0],x[0][0],x[0][1],x[0][1]],[x[1][0],x[1][0],x[1][1],x[1][1]]);
    let out = if k == 1 {
        super::nurbs::Net::of(net.du,1,net.uknots.clone(),out_v.to_vec(),y.iter().map(|r| vec![r[0],r[r.len()-1]]).collect(),None)
    } else { super::nurbs::Net::of(1,net.dv,out_u.to_vec(),net.vknots.clone(),vec![y[0].clone(),y[y.len()-1].clone()],None) };
    (out.domain() != net.domain()).then(|| Surface::BSpline(*frame,std::sync::Arc::new(out)))
}

/// Whether two knots are one, a rounding apart.
fn one_knot(p: f64,q: f64) -> bool { (p-q).abs() <= part::ROUNDED*(1.+p.abs()) }

fn knots_alike(a: &[f64],b: &[f64]) -> bool { a.len() == b.len() && a.iter().zip(b).all(|(&p,&q)| one_knot(p,q)) }

/// Two clamped splines of one degree over one domain, each with every knot of the other's inserted
/// as often as the other has it (two knots a rounding apart read as one): the same curve has then
/// the same poles. `None` where a knot would be inserted past its degree.
fn refined_alike(mut x: super::nurbs::BSpline,mut y: super::nurbs::BSpline) -> Option<(super::nurbs::BSpline,super::nurbs::BSpline)> {
    let d = x.degree;
    let inner = |c: &super::nurbs::BSpline| -> Vec<(f64,usize)> {
        let [lo,hi] = c.domain();
        let mut out: Vec<(f64,usize)> = Vec::new();
        for &k in &c.knots {
            if one_knot(k,lo) || one_knot(k,hi) { continue }
            match out.last_mut() { Some(l) if one_knot(l.0,k) => l.1 += 1,_ => out.push((k,1)) }
        }
        out
    };
    for _ in 0..2 {
        let (a,b) = (inner(&x),inner(&y));
        for &(k,m) in &b {
            if m > d { return None }
            let (at,have) = a.iter().find(|q| one_knot(q.0,k)).map_or((k,0),|&q| q);
            for _ in have..m { x = x.with_knot(at); }
        }
        std::mem::swap(&mut x,&mut y);
    }
    knots_alike(&x.knots,&y.knots).then_some((x,y))
}

/// Whether two swept curves are one curve once `seen` takes out the motion that sweeps them: the
/// same degree, knots a rounding apart and poles within `tol`, or else equal outright.
fn same_curve(c: &Curve,d: &Curve,tol: Tol,seen: &dyn Fn(V) -> V) -> bool {
    match (c,d) {
        (Curve::BSpline(a),Curve::BSpline(b)) => {
            let poles_alike = |a: &super::nurbs::BSpline,b: &super::nurbs::BSpline| a.poles.len() == b.poles.len()
                && a.poles.iter().zip(&b.poles).all(|(&p,&q)| norm(sub(seen(p),seen(q))) <= tol.length());
            if a.degree == b.degree && knots_alike(&a.knots,&b.knots) && poles_alike(a,b) { return true }
            // (one run on past the other's ends, `BSpline::run_on`, a strip carried on past its
            // face's edge; one with knots inserted or its degree raised, the same curve written
            // with more poles: the same over the domain they share, as `one_net` reads two
            // sheets, each refined to the other's knots)
            if a.periodic || b.periodic || a.weights.is_some() != b.weights.is_some() { return false }
            let ([a0,a1],[b0,b1]) = (a.domain(),b.domain());
            let u = [a0.max(b0),a1.min(b1)];
            if !(u[0] < u[1]) || (u != [a0,a1] && u != [b0,b1]) { return false }
            if (0..=8).any(|k| { let t = u[0]+(u[1]-u[0])*k as f64/8.; norm(sub(seen(a.point(t)),seen(b.point(t)))) > tol.length() }) { return false }
            let degree = a.degree.max(b.degree);
            let (Ok(x),Ok(y)) = (a.segment(u).elevated(degree-a.degree),b.segment(u).elevated(degree-b.degree)) else { return false };
            let Some((x,y)) = refined_alike(x,y) else { return false };
            poles_alike(&x,&y)
        }
        // (two parallels of one curve, as far off it on one side)
        (Curve::Defined(x),Curve::Defined(y)) if let (Some(p),Some(q)) = (x.of::<PlaneParallel>(),y.of::<PlaneParallel>()) => {
            let [a,b] = [p.span[0].max(q.span[0]),p.span[1].min(q.span[1])];
            a < b && same_curve(&p.of,&q.of,tol,seen)
                && (0..=4).all(|k| { let t = a+(b-a)*k as f64/4.; norm(sub(seen(c.point(t)),seen(d.point(t)))) <= tol.length() })
        }
        _ => c == d,
    }
}

/// Whether two surfaces are the same surface, to `tol`. An affine image is read in its preimage,
/// the other surface carried back there and held to the tolerance shrunk by the map's greatest
/// stretch; two images neither of which is plain there are the same quadric or not known to be
/// one (`affine::Quadric::same`).
pub fn same(a: &Surface,b: &Surface,tol: f64) -> bool { same_within(a,b,Tol::new(tol)) }

/// `same` of a tolerance made (`Tol`): what the layer calls, its own in hand. Its arms for a plane,
/// a cylinder, a sphere, a cone and a torus have their necessary condition in `same_key`.
pub(crate) fn same_within(a: &Surface,b: &Surface,tol: Tol) -> bool {
    if let Some(met) = pulled_back(a,b,tol,false) { return matches!(met,Ssi::Same) }
    if let Some(c) = sheet_cylinder(a,tol) { return same_within(&c,b,tol) }
    if let Some(c) = sheet_cylinder(b,tol) { return same_within(a,&c,tol) }
    let (f,g) = (a.frame(),b.frame());
    let parallel = norm(cross(f.z,g.z)) <= part::PARALLEL;
    let on_axis = norm(cross(sub(g.o,f.o),f.z)) <= tol.length();
    match (a.clone(),b.clone()) {
        (Surface::Plane(_),Surface::Plane(_)) => parallel && dot(sub(g.o,f.o),f.z).abs() <= tol.length(),
        (Surface::Cylinder(_,r),Surface::Cylinder(_,s)) => parallel && on_axis && (r-s).abs() <= tol.length(),
        (Surface::Sphere(_,r),Surface::Sphere(_,s)) => norm(sub(g.o,f.o)) <= tol.length() && (r-s).abs() <= tol.length(),
        (Surface::Torus(_,big,r),Surface::Torus(_,bog,s)) =>
            parallel && norm(sub(g.o,f.o)) <= tol.length() && (big-bog).abs() <= tol.length() && (r-s).abs() <= tol.length(),
        (Surface::Cone(_,r,a1),Surface::Cone(_,s,a2)) => {
            if !(parallel && on_axis) { return false }
            // the same apex, half-angle and opening (a cone opens along z where its α is positive)
            let apex = |f: &Frame,r: f64,a: f64| cone_apex(f,r,a);
            let opens = |f: &Frame,a: f64| scale(f.z,a.signum());
            norm(sub(apex(f,r,a1),apex(g,s,a2))) <= tol.length() && (a1.abs()-a2.abs()).abs() <= part::PARALLEL
                && dot(opens(f,a1),opens(g,a2)) > 0.
        }
        // a curve swept along one direction, or turned about one axis, as the other is (a face
        // of the same profile, copied or cut): the same curve and the same line
        // (moved along the sweep, or turned about the axis, a B-spline's poles are where they were
        // with that motion taken out: along the direction, or to their meridian (ρ, z))
        (Surface::Extrusion(_,c),Surface::Extrusion(_,d)) => parallel
            && same_curve(&c,&d,tol,&|p| sub(p,scale(f.z,dot(p,f.z)))),
        // (a sheet swept straight along the extrusion's way, the same spline: one surface)
        (Surface::Extrusion(e,c),Surface::BSpline(_,n)) | (Surface::BSpline(_,n),Surface::Extrusion(e,c)) =>
            swept_profile(&n,e.z).is_some_and(|d| same_curve(&c,&Curve::BSpline(std::sync::Arc::new(d)),tol,&|p| sub(p,scale(e.z,dot(p,e.z))))),
        (Surface::Revolution(_,c),Surface::Revolution(_,d)) => parallel && on_axis
            && same_curve(&c,&d,tol,&|p| { let q = sub(p,f.o); let h = dot(q,f.z); [norm(sub(q,scale(f.z,h))),h,0.] }),
        // (a blend written as another is, section for section and carry for carry: a face's strip
        // cut from its own surface, a round's on a draft)
        (Surface::Defined(_,ref x),Surface::Defined(_,ref y)) if let (Some(bx),Some(by)) = (x.of::<super::blend::Blend>(),y.of::<super::blend::Blend>()) =>
            x == y || one_screwed_circle(bx,by,tol),
        (Surface::Plane(p),Surface::BSpline(_,n)) | (Surface::BSpline(_,n),Surface::Plane(p)) => net_in_plane(&n,&p,tol),
        (Surface::BSpline(_,m),Surface::BSpline(_,n)) => one_net(&m,&n,tol) || one_sweep(&m,&n,tol) || nets_in_one_plane(&m,&n,tol),
        // (a sheet's offset is one with an offset of the same sheet, or of it run on, as far off
        // it: a wall and the end of a round's piece cut off at it)
        (Surface::Offset(_,m,d),Surface::Offset(_,n,e)) => (d-e).abs() <= tol.length() && one_net(&m,&n,tol) && one_off(&m,d,&n,e,tol),
        (Surface::Cylinder(c,r),Surface::BSpline(_,n)) | (Surface::BSpline(_,n),Surface::Cylinder(c,r)) => {
            let z = unit(c.z);
            net_on_quadric(&n,&|x| { let q = sub(x,c.o); let h = dot(q,z); dot(q,q)-h*h-r*r },r.abs(),tol)
        }
        (Surface::Sphere(c,r),Surface::BSpline(_,n)) | (Surface::BSpline(_,n),Surface::Sphere(c,r)) =>
            net_on_quadric(&n,&|x| { let q = sub(x,c.o); dot(q,q)-r*r },r.abs(),tol),
        _ => false,
    }
}

/// **What two surfaces `same_within` holds the same agree in**: a point the surface fixes whatever
/// frame it is written in, and how far from the origin what the point is read from stands (`far`,
/// which `same_window` turns by `part::PARALLEL`).
#[derive(Clone,Copy,Debug)]
pub struct SameKey { pub at: V,pub far: f64 }

/// **A surface's key** (#1171), beside the predicate it is a necessary condition of: two surfaces of
/// one kind that `same_within` holds the same have their keys' points within `same_window` of each
/// other — a plane's the foot of the origin on it, a cylinder's the foot of the origin on its axis,
/// a sphere's and a torus's the centre, a cone's the apex. So a sweep of the keys misses no pair
/// (`boolean::classed_pairs`). None for a kind with no such point (or a cone with no finite apex):
/// it is compared with every surface of its kind. **An arm of `same_within` loosened, or one added
/// for a kind keyed here, is answered for here**, and
/// `same_surface::two_surfaces_the_same_have_their_keys_in_one_window` holds the two together.
pub fn same_key(s: &Surface) -> Option<SameKey> {
    let key = match *s {
        Surface::Plane(f) => { let z = unit(f.z); SameKey {at:scale(z,dot(f.o,z)),far:norm(f.o)} }
        Surface::Cylinder(f,_) => { let z = unit(f.z); SameKey {at:sub(f.o,scale(z,dot(f.o,z))),far:norm(f.o)} }
        Surface::Sphere(f,_) | Surface::Torus(f,..) => SameKey {at:f.o,far:0.},
        // (read by `same_within` as here, bit for bit: nothing turns it)
        Surface::Cone(f,r,half) => SameKey {at:cone_apex(&f,r,half),far:0.},
        _ => return None,
    };
    key.at.iter().all(|x| x.is_finite()).then_some(key)
}

/// How far apart the keys of two surfaces `same_within` holds the same may stand, neither read
/// from farther from the origin than `far`: the tolerance twice over, and what a turn of
/// `part::PARALLEL` (ten times over) moves a point that far out by.
pub fn same_window(tol: Tol,far: f64) -> f64 { 2.*tol.length()+10.*part::PARALLEL*(2.*far+1.) }

/// **Two surfaces are one over a region** (#961): `same` held over the box `region` alone — the
/// part of space faces on both may share — where `same` holds them over all of space. Two planes,
/// cylinders, cones or tori whose normals or axes lean a hair apart are one where every point of
/// either within the region stands within `tol` of the other: a plane stands off the other by a
/// linear function of where it is read, greatest at a corner of the region; a surface of
/// revolution is the other turned by the lean about a point of its axis and moved, and a point of
/// it moves by no more than the lean times its distance from that point (the farthest corner's),
/// the move and the difference of their sizes. A sphere has no axis, and `same` reads two spheres
/// by centre and radius alone; a swept curve's surface and a sheet are `same`'s (their sweep's or
/// their nets' reading, parallel to `1e-12`). So the angle two surfaces may lean apart and
/// still be one is the tolerance over the region's reach, not `same`'s fixed `1e-12`: two faces
/// drawn on one plane through points rounded to nine decimals lean `1e-10` apart, a hundredth of
/// the tolerance over a part a hundred millimetres across, and every point of one is on the other
/// (`Located::solid_place`) — read as two planes, their meeting was laid across both at a grazing
/// angle, and the complex could not order them round it (`faces … coincide along it`, `a piece …
/// touches … along no face of either`). Any other pair, or an empty region, is `same`'s.
///
/// What a point moves by bounds how far the two are apart and is more than it: a cone opening by another
/// angle has its apex far along its axis, its wall hardly moved. Two cylinders, cones or tori past the
/// bound are read one on the other (`near_axis::within`, #1973), and one where that shows them as near.
pub fn same_over(a: &Surface,b: &Surface,tol: f64,region: super::geom::Box3) -> bool {
    same_over_within(a,b,Tol::new(tol),region)
}

/// `same_over` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn same_over_within(a: &Surface,b: &Surface,tol: Tol,region: super::geom::Box3) -> bool {
    if same_within(a,b,tol) { return true }
    if !(0..3).all(|k| region.0[k] <= region.1[k]) { return false }
    let (f,g) = (a.frame(),b.frame());
    // only a lean the region can tell from none: past `1e-3` rad two surfaces are not one anywhere
    // their region is wider than a thousand tolerances, and `same` has read them
    let lean = norm(cross(f.z,g.z));
    if lean > LEAN_APART { return false }
    let corners: [V;8] = std::array::from_fn(|i| std::array::from_fn(|k| if i>>k & 1 == 0 { region.0[k] } else { region.1[k] }));
    // how far from `p` the region reaches
    let farthest = |p: V| corners.iter().map(|&c| distance(c,p)).fold(0.,f64::max);
    // **a surface of revolution leaning off another**: the second is the first turned by the lean
    // about a point `p` of the first's axis (which turns it onto the second's axis: the surface is
    // its own image under any turn about that axis), moved from `p` to the second's matching point
    // `q`, and changed in its own sizes by `sizes` at a distance `d` from `p` — a point of the first
    // within the region moved by no more than `lean d + |q − p| + sizes(d)`
    let moved = |p: V,q: V,sizes: &dyn Fn(f64) -> f64| { let d = farthest(p); lean*d+distance(p,q)+sizes(d) <= tol.length() };
    // the foot on the line through `o` along `z` of the region's middle
    let centre: V = std::array::from_fn(|k| 0.5*(region.0[k]+region.1[k]));
    let foot = |o: V,z: V| add(o,scale(z,dot(sub(centre,o),z)));
    let near = match (a,b) {
        (Surface::Plane(_),Surface::Plane(_)) => {
            // each corner read onto each plane, its height over the other
            let apart = |f: &Frame,g: &Frame| corners.iter().map(|&c| {
                let on = sub(c,scale(f.z,dot(sub(c,f.o),f.z)));
                dot(sub(on,g.o),g.z).abs()
            }).fold(0.,f64::max);
            apart(f,g).max(apart(g,f)) <= tol.length()
        }
        (&Surface::Cylinder(_,r),&Surface::Cylinder(_,s)) => {
            let p = foot(f.o,f.z);
            moved(p,add(g.o,scale(g.z,dot(sub(p,g.o),g.z))),&|_| (r.abs()-s.abs()).abs())
        }
        (&Surface::Cone(_,r,half),&Surface::Cone(_,s,kalf)) => {
            // apex to apex; the half-angles differing by `δ` part the two by `d sin δ` at a distance
            // `d` from the apex; each opening the same way
            let (sa,sb) = (half.dsin(),kalf.dsin());
            if !(sa.abs() > part::PARALLEL && sb.abs() > part::PARALLEL) { return false }
            let opens = |z: V,a: f64| scale(z,a.signum());
            if dot(opens(f.z,half),opens(g.z,kalf)) <= 0. { return false }
            let delta = (half.abs()-kalf.abs()).abs();
            moved(cone_apex(f,r,half),cone_apex(g,s,kalf),&|d| d*delta.min(1.))
        }
        (&Surface::Torus(_,big,r),&Surface::Torus(_,bog,s)) =>
            moved(f.o,g.o,&|_| (big-bog).abs()+(r.abs()-s.abs()).abs()),
        // a sphere has no axis: `same`'s reading (centres and radii) is already its reading over any
        // region; a swept curve's or a sheet's is `same`'s
        _ => false,
    };
    near || matches!((a,b),(Surface::Cylinder(..),Surface::Cylinder(..)) | (Surface::Cone(..),Surface::Cone(..)) | (Surface::Torus(..),Surface::Torus(..)))
        && super::near_axis::within(a,b,tol,region)
}

/// **A sheet is the sheet of one net**: two nets of the same degrees, knots and weights whose poles
/// stand within `tol` of each other are one surface, a point of either within `tol` of the other's
/// at its parameters (a B-spline is an affine combination of its poles) — a face's sheet and the
/// strip a round lays on it (`fillet::roll`), or a face copied. So are two whose domains overlap and
/// whose nets over the part they share are one so (`Net::segment`, exact): a net and itself carried
/// on past its domain by its own polynomials (`Net::extended`), as a round's strip running on past
/// a face's edge lies on it. A net reparameterised is not recognised.
fn one_net(m: &super::nurbs::Net,n: &super::nurbs::Net,tol: Tol) -> bool {
    if std::ptr::eq(m,n) { return true }
    if m.du != n.du || m.dv != n.dv || m.weights.is_some() != n.weights.is_some() { return false }
    let knots = |a: &[f64],b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(x,y)| (x-y).abs() <= part::ROUNDED*(1.+x.abs()));
    let weights = |a: &Option<Vec<Vec<f64>>>,b: &Option<Vec<Vec<f64>>>| match (a,b) {
        (Some(a),Some(b)) => a.len() == b.len() && a.iter().zip(b).all(|(x,y)| knots(x,y)),
        _ => true,
    };
    let same = |m: &super::nurbs::Net,n: &super::nurbs::Net| knots(&m.uknots,&n.uknots) && knots(&m.vknots,&n.vknots)
        && weights(&m.weights,&n.weights) && m.poles.len() == n.poles.len()
        && m.poles.iter().zip(&n.poles).all(|(a,b)| a.len() == b.len() && a.iter().zip(b).all(|(p,q)| distance(*p,*q) <= tol.length()));
    if same(m,n) { return true }
    // over the domain they share: first a few of its points, and only where those agree, the nets
    let [u,v] = shared_domain(m,n);
    if !(u[0] < u[1] && v[0] < v[1]) { return false }
    let at = |k: usize,s: [f64;2]| s[0]+(s[1]-s[0])*k as f64/2.;
    if (0..3).any(|i| (0..3).any(|j| distance(m.point(at(i,u),at(j,v)),n.point(at(i,u),at(j,v))) > tol.length())) { return false }
    same(&m.segment(u,v),&n.segment(u,v))
}

/// The part of their domains two nets share, along `u` and along `v`: each end before its start
/// where they share none.
fn shared_domain(m: &super::nurbs::Net,n: &super::nurbs::Net) -> [[f64;2];2] {
    let (a,b) = (m.domain(),n.domain());
    [0,1].map(|k| [a[k][0].max(b[k][0]),a[k][1].min(b[k][1])])
}

/// Whether two nets that are one (`one_net`) are one moved along their normals too, `d` off the one
/// and `e` off the other: poles a hair apart lean a normal by a hair over the net's rate, which the
/// distance multiplies, read at a few points of the domain they share.
fn one_off(m: &super::nurbs::Net,d: f64,n: &super::nurbs::Net,e: f64,tol: Tol) -> bool {
    let [u,v] = shared_domain(m,n);
    let at = |k: usize,s: [f64;2]| s[0]+(s[1]-s[0])*k as f64/4.;
    let off = |net: &super::nurbs::Net,d: f64,[u,v]: [f64;2]| { let (p,su,sv) = net.d1(u,v); add(p,scale(unit(cross(su,sv)),d)) };
    (0..5).all(|i| (0..5).all(|j| { let x = [at(i,u),at(j,v)]; !(distance(off(m,d,x),off(n,e,x)) > tol.length()) }))
}

/// **A sheet lying in a plane is that plane** (#780 C4): a B-spline surface, rational or not, lies
/// in the hull of its poles (its weights positive), so where every pole stands within `tol` of the
/// plane every point of it does — a fitted sheet a slide sweeps a flat face's strip into, which a
/// closed sweep's candidate holding that face's plane meets as a coincidence (A2), not as a touch
/// to trace. A sheet lying in the plane has its poles in it too (the distance from the plane is a
/// spline whose coefficients are the poles' distances), so nothing that lies in it is missed but
/// by its fit's rounding.
/// **A plane's cut of a net whose height over it runs with `v` alone** (#826): every column of
/// poles at one height over the plane (within `tol`), the heights rising or falling strictly down
/// the columns, as a section carried up a helix stands to a plane square to its axis. The height
/// on the net is then the B-spline in `v` of the columns' heights, monotone as they are, so the
/// plane cuts it at one `v`, found by bisection, along the iso line there: its poles each row's
/// curve in `v` read there, exactly the net's. Nothing where the plane misses the net's span; none
/// where the net is not such (a rational net too), for the cases after.
fn level_iso(net: &super::nurbs::Net,pl: &Frame,tol: Tol) -> Option<Ssi> {
    // (a net one linear span across is the case after's, read as it always was)
    if net.weights.is_some() || net.dv < 2 { return None }
    let height = |p: V| dot(pl.z,sub(p,pl.o));
    let heights: Vec<f64> = net.poles[0].iter().map(|&p| height(p)).collect();
    if net.poles.iter().any(|row| row.iter().zip(&heights).any(|(&p,&h)| (height(p)-h).abs() > tol.length())) { return None }
    let rising = heights[1] > heights[0];
    if heights.windows(2).any(|w| if rising { !(w[1] > w[0]) } else { !(w[1] < w[0]) }) { return None }
    let [_,[v0,v1]] = net.domain();
    let g = super::nurbs::BSpline::of(net.dv,net.vknots.clone(),heights.iter().map(|&h| [h,0.,0.]).collect(),None,false);
    let at = |v: f64| g.point(v)[0];
    let (lo,hi) = (at(v0),at(v1));
    if lo.min(hi) > tol.length() || lo.max(hi) < -tol.length() { return Some(Ssi::Curves(vec![])) }
    // the root, to the last bit: an end within `tol` of the plane is the end
    let v = if lo.abs() <= tol.length() { v0 } else if hi.abs() <= tol.length() { v1 } else {
        crate::util::roots::bisect(v0,v1,|x,y| 0.5*(x+y),|x,y| { let m = 0.5*(x+y); m != x && m != y },|v| (at(v) > 0.) == (lo > 0.)).0
    };
    let poles: Vec<V> = (0..net.poles.len()).map(|i| net.row(i).point(v)).collect();
    match super::nurbs::BSpline::new(net.du,net.uknots.clone(),poles) {
        Ok(c) => Some(Ssi::Curves(vec![Curve::BSpline(std::sync::Arc::new(c))])),
        Err(_) => None,
    }
}

fn net_in_plane(n: &super::nurbs::Net,p: &Frame,tol: Tol) -> bool {
    n.poles.iter().flatten().all(|&q| p.local(q)[2].abs() <= tol.length())
}

/// **A sheet lies on a quadric** (brep-bench's nurbs/drum-in-a-nurbs-sleeve: a sleeve's bore a
/// rational quadratic circle of nine poles carried along the axis, exactly the drum's cylinder):
/// `F`, the quadric's implicit — `ρ² − r²` about a cylinder's axis, `|x − c|² − r²` about a ball's
/// centre — is a polynomial of degree 2 in space, so over each span of knots `W² F(S(u, v))`, `W`
/// the sheet's weight, is a polynomial of degrees `2 du` and `2 dv`, and nothing anywhere on the span
/// if nothing at its `(2 du + 1) (2 dv + 1)` Chebyshev points; read there, it is no larger anywhere
/// on the span than the largest read times the Lebesgue constants of those points (`2 ln(n)/π + 1`
/// for `n` of them). So the sheet stands within `max |W² F| Λ_u Λ_v / (w² r)` of the quadric, `w`
/// its least weight (`W` a convex combination of the weights) and `r` the radius (`|ρ − r| = |F| /
/// (ρ + r)`): one surface where that is within `tol`.
fn net_on_quadric(n: &super::nurbs::Net,f: &dyn Fn(V) -> f64,r: f64,tol: Tol) -> bool {
    if !(r > 0.) { return false }
    let least = n.weights.as_ref().map_or(1.,|w| w.iter().flatten().copied().fold(f64::INFINITY,f64::min));
    if !(least > 0.) { return false }
    // the weight as a sheet of its own, its poles the weights along x
    let weight = n.weights.as_ref().map(|w| super::nurbs::Net::of(n.du,n.dv,n.uknots.clone(),n.vknots.clone(),w.iter().map(|row| row.iter().map(|&x| [x,0.,0.]).collect()).collect(),None));
    let spans = |knots: &[f64],d: usize,count: usize| -> Vec<[f64;2]> {
        knots[d..=count].windows(2).filter(|w| w[1] > w[0]).map(|w| [w[0],w[1]]).collect()
    };
    let (nu,nv) = (n.poles.len(),n.poles[0].len());
    let (ku,kv) = (2*n.du+1,2*n.dv+1);
    let lebesgue = |k: usize| 2.*(k as f64).dln()/std::f64::consts::PI+1.;
    let chebyshev = |[a,b]: [f64;2],k: usize| -> Vec<f64> {
        (0..k).map(|i| 0.5*(a+b)+0.5*(b-a)*(((2*i+1) as f64)*std::f64::consts::PI/(2*k) as f64).dcos()).collect()
    };
    // (the most `|W² F|` may read at a node and the sheet still stand within `tol`: past it at any
    // node, it does not — a sheet off the quadric is answered at its first node)
    let bar = tol.length()*least*least*r/(lebesgue(ku)*lebesgue(kv));
    let vs: Vec<Vec<f64>> = spans(&n.vknots,n.dv,nv).into_iter().map(|sv| chebyshev(sv,kv)).collect();
    spans(&n.uknots,n.du,nu).into_iter().all(|su| chebyshev(su,ku).into_iter().all(|u| vs.iter().flatten().all(|&v| {
        let w = weight.as_ref().map_or(1.,|m| m.point(u,v)[0]);
        (w*w*f(n.point(u,v))).abs() <= bar
    })))
}

/// **A sheet that is a cylinder** (brep-bench's boolean/thread-crest-on-the-shank-across-its-runout
/// and parts/threaded-shank-run-out-and-pointed: a thread's crest and its root, each its section's
/// side along the shank's axis screwed about it): a line along a screw's axis (`Blend::screwed_line`,
/// the section and its image carried back one), at a distance from it, is the cylinder about the
/// axis through the line — a screw keeps every point's distance from its axis, and a line along the
/// axis its way. Read so by `same` (the crest on the shank's cylinder, which as two surfaces
/// crossing met it at no angle and was refused) and by `intersect` (the root and the point's cone
/// in a circle, exact, where a trace of the sheet's own ended past the band's rails nowhere they
/// cross). `None` for any other surface.
fn sheet_cylinder(s: &Surface,tol: Tol) -> Option<Surface> {
    let b = s.defined::<super::blend::Blend>()?;
    let l = b.screwed_line()?;
    let out = sub(l.p0,l.centre);
    let r = norm(cross(out,l.axis));
    (r > tol.length() && norm(cross(l.run,l.axis)) <= tol.length())
        .then(|| Surface::Cylinder(Frame::about(add(l.centre,scale(l.axis,dot(out,l.axis))),l.axis),r))
}

/// **Two flat sheets in one plane are one surface** (brep-bench's nurbs/flat-bspline-slabs-united:
/// a bicubic and a biquadratic patch, each its square of the plane `z = 4`, overlapping in part):
/// each net's poles within `tol` of the plane the first's span (`offset::flat`), so each sheet —
/// its points convex combinations of its poles, its weights positive — lies within `tol` of it, as
/// `net_in_plane` reads a sheet against a plane. Read as two sheets crossing, they met at no angle
/// everywhere and were refused as nearly touching.
fn nets_in_one_plane(m: &super::nurbs::Net,n: &super::nurbs::Net,tol: Tol) -> bool {
    let positive = |n: &super::nurbs::Net| n.weights.as_ref().is_none_or(|w| w.iter().flatten().all(|&x| x > 0.));
    positive(m) && positive(n) && m.plane(tol.length()).is_some_and(|p| net_in_plane(n,&p,tol))
}

/// The apex of the cone of radius `r` at its frame's origin and half-angle `half` (not finite for
/// a cylinder's half-angle of nothing).
fn cone_apex(f: &Frame,r: f64,half: f64) -> V { let (sa,ca) = half.dsin_cos(); sub(f.o,scale(f.z,r*ca/sa)) }

/// `cone_apex` where it is finite: none for a half-angle within `1e-12` of nothing.
fn finite_apex(f: &Frame,r: f64,half: f64) -> Option<V> { (half.dsin().abs() > part::PARALLEL).then(|| cone_apex(f,r,half)) }

/// A cone's frame, half-angle and finite apex; none for any other surface.
pub fn cone_apex_of(s: &Surface) -> Option<(Frame,f64,V)> {
    let Surface::Cone(f,r,half) = *s else { return None };
    finite_apex(&f,r,half).map(|apex| (f,half,apex))
}

/// A point where a surface is a double cone (`tips_of`): the frame of its tangent cone there, `z`
/// along the axis, its half-angle and the point.
type Tip = (Frame,f64,V);

/// **A surface's points where it is a double cone**, each with the frame of its tangent cone there
/// (`z` along the axis), its half-angle and the point: a cone's apex (`cone_apex_of`), and a spindle
/// torus's two poles, where its lemon and its outer sheet meet on the axis (`r > |R|`, at `z =
/// ±√(r² − R²)`, each sheet leaving at `β` to the axis, `tan β = √(r² − R²) / |R|`: the meridian
/// circle's tangent there) — the tips of a lemon, at the corners of the Meissner bodies. None of a
/// torus whose poles are nearly one (a horn's, `r` within a part of `|R|`) or that is nearly a
/// ball about its centre (`R` within a part of `r`), whose tangent cone there is no cone.
pub(crate) fn tips_of(s: &Surface) -> Vec<Tip> {
    match *s {
        Surface::Cone(..) => cone_apex_of(s).into_iter().collect(),
        Surface::Torus(f,big,r) => {
            let (big,r) = (big.abs(),r.abs());
            if !(r > big*(1.+part::ALIGNED)) || !(big > r*part::ALIGNED) { return Vec::new() }
            let h = (r*r-big*big).sqrt();
            let half = h.datan2(big);
            [h,-h].into_iter().map(|z| (f,half,f.at([0.,0.,z]))).collect()
        }
        _ => Vec::new(),
    }
}

/// How the generators `d(u) = sin α (cos u x + sin u y) + cos α z` of the cone about `c` of
/// half-angle `half` read against `m`: `d·m = A + R cos(u − φ)`, as `(A, R, φ)`.
fn lean(c: &Frame,half: f64,m: V) -> (f64,f64,f64) {
    let (sa,ca) = half.dsin_cos();
    let (ax,ay) = (sa*dot(c.x,m),sa*dot(c.y,m));
    (ca*dot(c.z,m),ax.dhypot(ay),ay.datan2(ax))
}

/// **Two cones with one apex meet in lines through it** (#797), exactly: the generators of the
/// first, `d(u) = sin α (cos u x + sin u y) + cos α z` from the apex, that the second holds,
/// `(d·z′)² = cos² β` — `A + R cos(u − φ) = ±cos β`, two generators a sign or none. Traced, the
/// meeting of two spherical sectors sharing their apex crowded its steps toward the apex, where
/// both surfaces' curvature grows without bound, and its fit took 36 000 knots a curve. Where the
/// cones touch along a generator (a double root) that generator is theirs as well, the line the
/// two rest on one another along: the trace, where every point of the line is as near a meeting as
/// any other, found none and refused the pair (two cones of 60° at a corner of the grown Meissner
/// body, their axes 60° apart, the one's other nappe along the other). None where the apices part
/// by more than `tol` or the axes are one (the meridians' reading).
fn cones_at_one_apex((c,r,half): (&Frame,f64,f64),(k,s,kalf): (&Frame,f64,f64),tol: Tol) -> Option<Vec<Curve>> {
    let (p,q) = (finite_apex(c,r,half)?,finite_apex(k,s,kalf)?);
    if distance(p,q) > tol.length() || norm(cross(c.z,k.z)) <= part::PARALLEL { return None }
    let cb = kalf.dcos();
    if !(cb.abs() > part::PARALLEL) { return None }
    generators(c,half,scale(add(p,q),0.5),k.z,&[cb,-cb],true)
}

/// **A cone and a cone or a cylinder tangent along a generator they share meet in that line, twice
/// over, and a conic** (#1170): the line in both, their axes in the one plane through it, so the two
/// have one tangent plane all along it. With `x` along the line, `h` along that plane's normal and
/// `y` square to both, a cone of half-angle `α` with its apex at `x = s` is `2 t (x − s) h +
/// (t² − 1) h² = y²`, `t = ± tan α` as its axis leans to `h` along `x`, and a cylinder of radius `r`
/// `± 2 r h − h² = y²`: either is `2 (t x + c) h + (t² − 1) h² = y²`. The difference of two is `h`
/// times the plane `2 (t₁ − t₂) x + 2 (c₁ − c₂) + (t₁² − t₂²) h = 0`: the tangent plane, which holds
/// the line, and one crossing the line at `x₀ = (c₂ − c₁) / (t₁ − t₂)`, which holds the rest of the
/// meeting, `y² + k h² = K h` with `k = 1 + t₁ t₂` and `K = 2 (t₁ x₀ + c₁)` — an ellipse where
/// `k > 0`, a hyperbola where `k < 0`, through the line at `x₀`, where the two curve alike and touch
/// closer than second order. Each branch is kept where it is on the nappe each surface is. Two whose
/// axes are parallel (`t₁ = t₂`) meet in the line alone (`parallel_touch`).
///
/// Traced, the line had no way to march along and the conic none through `x₀`, where the two part
/// as the square of the way along it. None where two apices are within `tol` of one another
/// (`cones_at_one_apex`), or the two are not tangent so.
fn along_a_generator((c,r,half): (&Frame,f64,f64),other: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    // a cone's apex, its axis the way its surface opens from there, and its half-angle
    let opened = |f: &Frame,r: f64,half: f64| (half.dcos() > part::PARALLEL).then_some(())
        .and_then(|()| Some((finite_apex(f,r,half)?,scale(unit(f.z),half.signum()),half.abs())));
    let (p,axis,alpha) = opened(c,r,half)?;
    let cone = match other { Surface::Cone(f,r,half) => Some(opened(f,*r,*half)?),_ => None };
    if cone.is_some_and(|(q,..)| distance(p,q) <= tol.length()) { return None }
    // the other's axis, and what a line of it stands off that by; a point of the axis
    let (o,theirs,beta) = cone.unwrap_or_else(|| { let f = other.frame(); (f.o,unit(f.z),0.) });
    let square = cross(axis,theirs);
    if norm(square) <= part::PARALLEL { return None }
    let phi = norm(square).datan2(dot(axis,theirs));
    let square = unit(square);
    let e = cross(square,axis);
    // of the cone's two generators in the plane its axis and the other's way span, the one the other
    // holds, tangent there to the plane square to that one: a second cone's through its apex, a
    // cylinder's its radius off its axis, the way of that plane's normal
    [alpha,-alpha].into_iter().find_map(|theta| {
        if [beta,-beta].iter().all(|b| (theta-phi-b).dsin().abs() > part::ALIGNED) { return None }
        let (sn,cs) = theta.dsin_cos();
        let g = add(scale(axis,cs),scale(e,sn));
        let n = cross(square,g);
        let off = { let v = sub(o,p); sub(v,scale(g,dot(v,g))) };
        // `(t, c)` of a cone whose apex is `s` along the line
        let of_cone = |axis: V,half: f64,s: f64| {
            let t = if (dot(axis,n) < 0.) == (dot(axis,g) < 0.) { half.dtan() } else { -half.dtan() };
            (t,-t*s)
        };
        let (ta,ca) = of_cone(axis,alpha,0.);
        let (tb,cb) = match (cone,other) {
            (Some(_),_) if norm(off) <= tol.length() => of_cone(theirs,beta,dot(sub(o,p),g)),
            (None,&Surface::Cylinder(_,r)) => {
                let rise = r.copysign(dot(off,n));
                if distance(off,scale(n,rise)) > tol.length() { return None }
                (0.,rise)
            }
            _ => return None,
        };
        let mut out = vec![Curve::Line {p,d:g}];
        let x0 = (cb-ca)/(ta-tb);
        // (the two axes parallel but for rounding: the conic is past any part)
        if x0.abs() <= part::FARTHEST {
            let conic = Conic {o:add(p,scale(g,x0)),h:sub(n,scale(g,0.5*(ta+tb))),y:square,k:1.+ta*tb,big:2.*(ta*x0+ca)};
            out.extend(conic.curves(&|x| dot(sub(x,p),axis) > 0. && cone.is_none_or(|(q,axis,_)| dot(sub(x,q),axis) > 0.))?);
        }
        Some(out)
    })
}

/// How far from its vertex an open conic of two rounds is written (absolute, mm: `Conic`): past any
/// part's faces.
const CONIC_REACH: f64 = 1e6;

/// **A conic through the point `o`**, tangent there to `y`: the points `o + h h⃗ + y y⃗` with
/// `y² + k h² = K h` (`big` is `K`; `y⃗` a unit square to `h⃗`). Read from the point, not the centre,
/// which runs off to nowhere as the conic passes through a parabola (`k = 0`).
struct Conic { o: V,h: V,y: V,k: f64,big: f64 }

impl Conic {
    /// Its curves, each branch only where `keep` holds of its vertex: an ellipse whole, where it is
    /// no longer than `CONIC_REACH`, else each branch out to there, exact arcs
    /// (`arcs`). The branch through `o` is `(h, y) = K (s², s) / (1 + k s²)`; a hyperbola's other,
    /// `s` past `1 / √−k`, is read by `1 / s`: `−K (1, s) / (−k − s²)`, its vertex at `h = K / k`.
    fn curves(&self,keep: &dyn Fn(V) -> bool) -> Option<Vec<Curve>> {
        let &Conic {o,h,y,k,big} = self;
        let (long,size) = (norm(h),big.abs());
        let mut out = Vec::new();
        if keep(o) {
            if k > 0. && size*long <= CONIC_REACH*k {
                let centre = add(o,scale(h,0.5*big/k));
                out.push(Curve::Ellipse(Frame::new(centre,cross(h,y),h),0.5*size*long/k,0.5*size/k.sqrt()));
            } else {
                // `s` where the branch has come a height `z`: `s² = z / (|K| − k z)`
                let s = |z: f64| (z/(size-k*z)).sqrt();
                out.push(self.arcs(&s,size,&|a,b| [big*a*b,0.5*big*(a+b),1.+k*a*b])?);
            }
        }
        let other = add(o,scale(h,big/k));
        if k < 0. && size*long <= -CONIC_REACH*k && keep(other) {
            // (from its own vertex: `s² = k² z / (|K| − k z)`)
            let s = |z: f64| -k*(z/(size-k*z)).sqrt();
            out.push(self.arcs(&s,size/-k,&|a,b| [-big,-0.5*big*(a+b),-k-a*b])?);
        }
        Some(out)
    }
    /// A branch as one rational quadratic B-spline, cut where it has come `size / 4` from its vertex
    /// along `h⃗`, and each four times the last out to `CONIC_REACH`: `s` its parameter there (the
    /// branch even about `s = 0`), `form` the polar form of its homogeneous `[h, y, 1]`. Each
    /// stretch is written with ends of weight one, over a stretch of parameter that has the curve
    /// run on at one rate where two join.
    fn arcs(&self,s: &dyn Fn(f64) -> f64,size: f64,form: &dyn Fn(f64,f64) -> [f64;3]) -> Option<Curve> {
        let reach = CONIC_REACH/norm(self.h);
        let mut cuts = vec![0.];
        let mut z = (0.25*size).min(reach);
        loop {
            cuts.push(s(z));
            if z >= reach { break }
            z = (4.*z).min(reach);
        }
        let cuts: Vec<f64> = cuts[1..].iter().rev().map(|x| -x).chain(cuts.iter().copied()).collect();
        let at = |[h,y,w]: [f64;3]| add(self.o,add(scale(self.h,h/w),scale(self.y,y/w)));
        let (mut poles,mut weights,mut knots) = (vec![at(form(cuts[0],cuts[0]))],vec![1.],vec![0.;3]);
        // the rate the last stretch ended at
        let mut rate = None;
        for (i,c) in cuts.windows(2).enumerate() {
            let (fa,fm,fb) = (form(c[0],c[0]),form(c[0],c[1]),form(c[1],c[1]));
            let (a,m,b) = (at(fa),at(fm),at(fb));
            let wm = fm[2]/(fa[2]*fb[2]).sqrt();
            let span = rate.map_or(1.,|r| 2.*wm*distance(a,m)/r);
            rate = Some(2.*wm*distance(m,b)/span);
            poles.extend([m,b]);
            weights.extend([wm,1.]);
            let t = knots[knots.len()-1]+span;
            knots.extend(vec![t;if i+2 == cuts.len() { 3 } else { 2 }]);
        }
        Some(Curve::BSpline(std::sync::Arc::new(super::nurbs::BSpline::rational(2,knots,poles,weights).ok()?)))
    }
}

/// The generators from `p` (the apex) of the cone about `c` of half-angle `half` whose ways
/// `d(u) = sin α (cos u x + sin u y) + cos α z` read each of `targets` against `m`: `d·m = t`, that is
/// `A + R cos(u − φ) = t`, two generators a target or none. A target that is a double root (the
/// cone touching along one) gives that one where `touch`, and none at all otherwise. None where `R`
/// vanishes (`m` along the axis: every generator alike).
fn generators(c: &Frame,half: f64,p: V,m: V,targets: &[f64],touch: bool) -> Option<Vec<Curve>> {
    let (sa,ca) = half.dsin_cos();
    let roots = generator_roots(c,half,m,targets)?;
    if !touch && roots.iter().any(|&(_,double)| double) { return None }
    Some(roots.into_iter().map(|(u,_)| { let (su,cu) = u.dsin_cos(); Curve::Line {p,d:c.dir([sa*cu,sa*su,ca])} }).collect())
}

/// The angles `u` about the cone's axis of the generators `generators` lays, each with whether it is
/// a double root: a generator the cone touches along, where at any other it crosses.
fn generator_roots(c: &Frame,half: f64,m: V,targets: &[f64]) -> Option<Vec<(f64,bool)>> {
    let (a0,big_r,phi) = lean(c,half,m);
    if !(big_r > part::LENGTH_NOUGHT) { return None }
    let mut out = Vec::new();
    for &target in targets {
        let x = (target-a0)/big_r;
        if (x.abs()-1.).abs() <= part::ALIGNED {
            out.push((if x > 0. { phi } else { phi+std::f64::consts::PI },true));
            continue
        }
        if x.abs() > 1. { continue }
        let w = x.dacos();
        out.extend([(phi-w,false),(phi+w,false)]);
    }
    Some(out)
}

/// **A plane through a cone's apex meets it in the generators it holds**, exactly: those square
/// to its normal `n` (`generators`, the target `0`), two where the plane leans to the axis by more
/// than they do (brep-bench's singular/cone-cut-aslant-through-its-apex; the plane through the
/// axis is read before this, its lines from the rim). Traced, an
/// aslant plane's meeting crowded its steps toward the apex, where the cone's curvature grows
/// without bound, past a hundred thousand points, and was refused there as a near touch. None where
/// the plane misses the apex by more than `tol`, holds one generator alone (touching along it, read
/// by the gap before this), or none (the apex its only point on the cone, left to the trace).
fn plane_through_apex(pl: &Frame,c: &Frame,r: f64,half: f64,tol: Tol) -> Option<Vec<Curve>> {
    if !(half.dsin().abs() > part::PARALLEL) || !(half.dcos().abs() > part::PARALLEL) { return None }
    let apex = cone_apex(c,r,half);
    let n = unit(pl.z);
    if dot(n,sub(apex,pl.o)).abs() > tol.length() { return None }
    generators(c,half,apex,n,&[0.],false).filter(|g| !g.is_empty())
}

/// The points where either of `a` and `b` is a double cone (`tips`, each surface's `tips_of`) that the
/// other holds (`trace_landing`'s march ends there: `apex_ahead`).
fn apices_held(a: &Surface,b: &Surface,tips: &[Vec<Tip>;2],tol: Tol) -> Vec<V> {
    [(&tips[0],b),(&tips[1],a)].into_iter()
        .flat_map(|(of,o)| of.iter().map(|x| x.2).filter(|&x| o.implicit(x).abs() <= tol.flat()))
        .collect()
}

/// The nearest vertex of `seeds` ahead of a march stopped at `p`, heading along `t`: within a step
/// `h` of it, and not where it stands.
fn vertex_ahead(seeds: &[V],p: V,t: V,h: f64,tol: Tol) -> Option<V> {
    seeds.iter().copied().filter(|&s| {
        let d = distance(s,p);
        d > tol.length() && d <= h+tol.flat() && dot(sub(s,p),t) > 0.7*d
    }).min_by(|x,y| distance(*x,p).total_cmp(&distance(*y,p)))
}

/// **A march's next step reaches a double cone's apex the other surface holds** (`trace_landing`): of
/// `apices` (`apices_held`), the one within the step `h` ahead of `p` along `t`, the march's way.
fn apex_ahead(apices: &[V],p: V,t: V,h: f64,tol: Tol) -> Option<V> {
    // (past the march's own point, within a step, and ahead along it: a branch through the apex
    // runs at it, its chord within 26° of the march's tangent)
    apices.iter().copied().find(|&x| {
        let d = distance(x,p);
        d > tol.length() && d <= h && dot(sub(x,p),t) >= 0.9*d
    })
}

/// **A cone's apex that another surface touches there alone** (brep-bench's
/// tangent/wide-cone-tip-on-a-block-aslant and cone-tip-on-a-ball-aslant: a cone stood on its apex,
/// leaning, on a block's top or a ball's): `p` within the tolerance of a point where either surface
/// is a double cone (`tips_of`: a cone's apex, a spindle torus's pole), lying on the other, whose
/// tangent plane there leaves every generator of the tangent cone to one side, each leaning off it
/// by more than `SHALLOW` — `n·d(u) = A + R cos(u − φ)` (`lean`) one-signed, `|A| − R > SHALLOW`.
/// Near the apex the other surface is its tangent plane to first order and each generator leaves it
/// at that slope, so the two meet there in the apex alone: nothing to trace. (The cone's gradient at
/// its apex is no normal, and a march from there along their cross product left both surfaces and
/// came back to the apex as a loop of six points, an edge through the block; from a lemon's tip on
/// the plane of a face through it, the Meissner body's wedge, the search for loops no edge crosses
/// found the tip and could trace nothing from it.)
///
/// **Two surfaces each a double cone at one point meet there alone where no sheet of the one's
/// tangent cone crosses a sheet of the other's** (`cones_apart`): to first order their meeting
/// near the point is the generators the two tangent cones share, and sheets whose axes stand apart
/// by more than the sum of their half-angles, or less than the difference, share none — two lemons
/// of the Meissner body tip to tip at a corner, each leaving at 30° about edges 60° apart, their
/// sheets touching along the generator between them. A march from such a point read a tangent off
/// the gradients there, which are no normals, and was refused as nearly touching. Two sheets
/// touching along a generator that part only at second order are read as apart here: what crosses
/// there arrives by a march along it, refused at the point as ill-conditioned, never built without
/// it. Two cones with one apex are read before this (`cones_at_one_apex`). `tips` is each surface's
/// `tips_of`, read once by whoever asks of many points.
fn apex_alone(a: &Surface,b: &Surface,tips: &[Vec<Tip>;2],p: V,tol: Tol) -> bool {
    [(&tips[0],&tips[1],b),(&tips[1],&tips[0],a)].into_iter().any(|(of,others,o)| of.iter().any(|(f,half,apex)| {
        if distance(*apex,p) > tol.flat() || o.implicit(*apex).abs() > tol.flat() { return false }
        let mut theirs = others.iter().filter(|x| distance(x.2,*apex) <= tol.flat()).peekable();
        if theirs.peek().is_some() { return theirs.all(|(g,kalf,_)| cones_apart((f,*half),(g,*kalf))) }
        let g = o.gradient(*apex);
        if !(norm(g) > 0.) { return false }
        let (a0,big_r,_) = lean(f,*half,unit(g));
        a0.abs()-big_r > SHALLOW
    }))
}

/// Whether the double cones about the axes of `f` and `g` of half-angles `half` and `kalf`, with one
/// apex, share no generator but where two sheets touch: every root `cones_at_one_apex` lays a
/// generator at a double one. Two about one line share none but where their half-angles are alike,
/// one cone, which meet along every generator.
pub fn cones_apart((f,half): (&Frame,f64),(g,kalf): (&Frame,f64)) -> bool {
    let cb = kalf.dcos();
    match generator_roots(f,half,unit(g.z),&[cb,-cb]) {
        Some(roots) => roots.iter().all(|&(_,double)| double),
        None => (half.abs()-kalf.abs()).abs() > part::ALIGNED,
    }
}

/// **The name a row of the pair forms is bypassed by** (#810, #1083): each closed form `intersect`
/// reads a pair by (`FORMS`), so a test can turn one off and see the pair traced or read by the
/// rows after it. Among them the touches a sweep's construction puts one surface at beside another
/// (#780 R5), which the closed class gives its arrangement by construction (`topo::Given`), so a
/// sweep is shown to build through its given touches alone.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Recognised {
    /// Two planes: their line, or none.
    Planes,
    /// Two surfaces about one axis: the circles where their meridians cross (`coaxial`).
    Coaxial,
    /// Two cones about one apex: the generators they share (`cones_at_one_apex`).
    ConesAtOneApex,
    /// Two cones, or a cone and a cylinder, tangent along a generator they share: that line and a
    /// conic (`along_a_generator`).
    AlongAGenerator,
    /// A leaning round face at a pose of a turn against the surface its own contact turns into
    /// (#780 C3, `own_contact`).
    OwnContact,
    /// A plane or a cylinder holding a sharp circle against the ring the circle turns into (#780 L2,
    /// `plane_holding_rim`, `side_holding_rim`).
    RimHeld,
    /// A plane against the surface of revolution of a round face's contact (#780 L2): its cut
    /// (`plane_contact_section`).
    ContactSection,
    /// A plane and a cylinder (`plane_cylinder`).
    PlaneCylinder,
    /// A ball in a tube of its radius (`ball_in_tube`).
    BallInTube,
    /// A cylinder along a torus's tube (`tube_along_torus`).
    TubeAlongTorus,
    /// Two tori touching (`tori_touching`).
    ToriTouching,
    /// A plane through a torus's axis: its meridian (`torus_meridian`).
    TorusMeridian,
    /// A plane and a cone (`plane_cone`).
    PlaneCone,
    /// A plane an extrusion's sweep crosses (`plane_extrusion`).
    PlaneExtrusion,
    /// An extrusion against a surface its swept curve's points carried along the sweep meet
    /// (`extruded`).
    Extruded,
    /// A torus at a pose of a slide against the cylinder its contact sweeps (#805, `slid_touch`).
    SlidTouch,
    /// A slid contour's cylinder against a plane or another's (`slid_meeting`).
    SlidContour,
    /// A plane cutting a flat face's wall (`wall_plane`).
    WallPlane,
    /// A plane cutting a sheet one linear span across (`plane_sheet`).
    PlaneSheet,
    /// Two cylinders whose axes are parallel (`parallel_cylinders`).
    ParallelCylinders,
    /// A cylinder or a cone touching another along a line, their axes parallel (`parallel_touch`).
    ParallelTouch,
    /// Two surfaces clear of one another, or resting on one another at a point alone (`apart`).
    Apart,
    /// Two cylinders whose axes lean apart (`crossed_cylinders`).
    CrossedCylinders,
    /// A plane and a quadric of revolution (`plane_quadric`).
    PlaneQuadric,
    /// A plane holding a rail of a ruled sheet (`rail_in_plane`).
    RailInPlane,
    /// A plane and a draft: its section, or its leaning cut (`drafts::Draft::cut`, `slanted`).
    DraftCut,
    /// Two faces leaning off one curve: its parallel where they cross (`drafts::drafts_meeting`).
    Drafts,
    /// A swept section's patch under a screw or carried round a cylinder about its axis
    /// (`screwed_meeting`, `carried_round`).
    Screwed,
}

impl Recognised {
    /// Its bit among those `util::bypass` holds.
    fn bit(self) -> u64 { 1 << self as u32 }
}

/// **A cylinder about the axis a sheet carries its section round or along** (a swept solid's
/// contact sheet against a rod about the screw's axis, or a trim's reach, `swept::trim::Reach`): a
/// screw about the axis, or a slide along it, keeps every point's distance from the axis, so the
/// sheet `carry_v(A(u))` meets the cylinder exactly along the paths of the section's points on it —
/// the sheet's `Iso` at each of the section's crossings of the cylinder, read by
/// `query::curve_surface`. A sheet whose two edges differ (a loft), a carry about another line, a
/// section touching the cylinder or a reading refused: `None`, and the meeting is traced.
fn carried_round(a: &Surface,b: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let (cy,r,s) = match (a,b) {
        (Surface::Cylinder(cy,r),s) | (s,Surface::Cylinder(cy,r)) => (*cy,*r,s),
        _ => return None,
    };
    let sheet = s.defined::<super::blend::Blend>()?;
    if sheet.a != sheet.b || sheet.ta != sheet.tb { return None }
    let z = unit(cy.z);
    let along = |d: V| norm(d) > 0. && norm(cross(unit(d),z)) <= part::PARALLEL;
    match sheet.carry {
        Carry::Screw {center,axis,..} if along(axis) && super::geom::off_axis(center,cy.o,z) <= part::PART*(1.+r) => {}
        Carry::Line {delta} if along(delta) => {}
        _ => return None,
    }
    let [t0,t1] = sheet.ta;
    if t0 == t1 { return None }
    let crate::query::Meets::At(roots) = crate::query::curve_surface(&sheet.a,[t0.min(t1),t0.max(t1)],&Surface::Cylinder(cy,r),tol.length()) else { return None };
    if roots.iter().any(|&(_,touch)| touch) { return None }
    let sheet = s.defined_shared::<super::blend::Blend>()?;
    Some(roots.into_iter().map(|(t,_)| crate::blend::Iso::curve(sheet.clone(),((t-t0)/(t1-t0)).clamp(0.,1.))).collect())
}

/// **`f` with the recognitions `forms` bypassed** (#810): `intersect` leaves those pairs to be traced
/// unless their meeting is given, here and on the threads `util::par` runs `f`'s work on
/// (`util::bypass`).
pub fn bypassing<R>(forms: &[Recognised],f: impl FnOnce() -> R) -> R {
    crate::util::bypass::under(forms.iter().fold(crate::util::bypass::current(),|m,&r| m | r.bit()),f)
}

/// Where two surfaces meet (`tol` a length).
pub fn intersect(a: &Surface,b: &Surface,tol: f64) -> Ssi { resting_within(a,b,Tol::new(tol)).0 }

/// **`intersect`, and where the two rest on one another at a point alone, that point** (#994,
/// `apart`): a meeting in no curve that is the whole of it but for the touch, which an edge lying
/// in either surface meets the other at alone (`meeting::Shared::known`). `None` beside every
/// other meeting.
pub fn meeting_resting(a: &Surface,b: &Surface,tol: f64) -> (Ssi,Option<V>) {
    resting_within(a,b,Tol::new(tol))
}

/// `meeting_resting` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn resting_within(a: &Surface,b: &Surface,tol: Tol) -> (Ssi,Option<V>) {
    let mut rest = None;
    (meeting_of(a,b,tol,&mut rest),rest)
}

fn meeting_of(a: &Surface,b: &Surface,tol: Tol,rest: &mut Option<V>) -> Ssi {
    if let Some(met) = pulled_back(a,b,tol,true) { return met }
    if same_within(a,b,tol) { return Ssi::Same }
    // a sheet that is a cylinder meets the other as its cylinder does (`sheet_cylinder`)
    if let Some(c) = sheet_cylinder(a,tol) { return meeting_of(&c,b,tol,rest) }
    if let Some(c) = sheet_cylinder(b,tol) { return meeting_of(a,&c,tol,rest) }
    let bypassed = crate::util::bypass::current();
    let (ka,kb) = (a.kind(),b.kind());
    let mut pair = Pair {a,b,tol,rest};
    for &Form(x,y,way,name,read) in FORMS {
        if bypassed & name.bit() != 0 { continue }
        let given = is(x,ka) && is(y,kb);
        let mut met = if given { read(a,b,&mut pair) } else { None };
        let again = matches!(way,Way::Both) || !given;
        if met.is_none() && again && is(x,kb) && is(y,ka) { met = read(b,a,&mut pair) }
        if let Some(met) = met { return met }
    }
    Ssi::Traced
}

/// The kinds a row of `FORMS` reads on one side (`Surface::kind`); none is any.
type Kinds = &'static [&'static str];
const ANY: Kinds = &[];
const PLANE: Kinds = &["plane"];
const CYLINDER: Kinds = &["cylinder"];
const CONE: Kinds = &["cone"];
const ROUND: Kinds = &["cylinder","cone"];
const SPHERE: Kinds = &["sphere"];
const TORUS: Kinds = &["torus"];
const EXTRUSION: Kinds = &["extrusion"];
const REVOLUTION: Kinds = &["revolution"];
const BSPLINE: Kinds = &["bspline"];
const BLEND: Kinds = &["blend"];
const FAMILY: Kinds = &["family"];
const DRAFTED: Kinds = &["blend","extrusion"];

/// Whether a surface of kind `kind` is of `kinds`.
fn is(kinds: Kinds,kind: &str) -> bool { kinds.is_empty() || kinds.contains(&kind) }

/// **Which way round a row of `FORMS` reads a pair**, as a match arm's patterns did.
#[derive(Clone,Copy)]
enum Way {
    /// The first way the kinds fit, alone (a row of one kind on both sides reads the pair as given).
    One,
    /// As given, and where that reads nothing the other way round: each way the kinds fit.
    Both,
}

/// **A pair form** (#1083): the kinds it reads on either side, which way round, the name
/// `bypassing` turns it off by, and the form — the meeting of `x` (of the first kinds) and `y` (of
/// the second), or none, and the pair goes on to the next row.
#[derive(Clone,Copy)]
struct Form(Kinds,Kinds,Way,Recognised,Read);

/// A pair form's form (`Form`).
type Read = fn(&Surface,&Surface,&mut Pair) -> Option<Ssi>;

/// What a form reads beside its two surfaces: the pair as `intersect` was given it, the tolerance,
/// and where the two rest on one another at a point alone (`apart`).
struct Pair<'p> { a: &'p Surface,b: &'p Surface,tol: Tol,rest: &'p mut Option<V> }

/// **Where two surfaces meet in closed form, pair by pair** (#1083): `meeting_of` reads the rows in
/// order and the first that answers is the meeting; a pair no row answers is traced. Each row
/// names its kinds, and a surface defined by a feature (`Surface::Defined`) is read by its kind as
/// every other is.
const FORMS: &[Form] = &[
    Form(PLANE,PLANE,Way::One,Recognised::Planes,planes),
    Form(ANY,ANY,Way::One,Recognised::Coaxial,|_,_,p| coaxial(p.a,p.b,p.tol)),
    Form(CONE,CONE,Way::One,Recognised::ConesAtOneApex,|x,y,p| {
        let (Surface::Cone(c,r,half),Surface::Cone(k,s,kalf)) = (x,y) else { return None };
        cones_at_one_apex((c,*r,*half),(k,*s,*kalf),p.tol).map(Ssi::Curves)
    }),
    Form(CONE,ROUND,Way::Both,Recognised::AlongAGenerator,|x,y,p| {
        let Surface::Cone(c,r,half) = x else { return None };
        along_a_generator((c,*r,*half),y,p.tol).map(Ssi::Curves)
    }),
    Form(ROUND,REVOLUTION,Way::Both,Recognised::OwnContact,|x,y,p| {
        let Surface::Revolution(_,c) = y else { return None };
        own_contact(x,c,p.tol).map(Ssi::Curves)
    }),
    Form(PLANE,REVOLUTION,Way::Both,Recognised::RimHeld,|x,y,p| {
        let (Surface::Plane(pl),Surface::Revolution(_,c)) = (x,y) else { return None };
        plane_holding_rim(pl,c,p.tol).map(Ssi::Curves)
    }),
    Form(PLANE,REVOLUTION,Way::Both,Recognised::ContactSection,|x,y,_| {
        let (Surface::Plane(pl),Surface::Revolution(_,c)) = (x,y) else { return None };
        plane_contact_section(pl,c).map(Ssi::Curves)
    }),
    Form(CYLINDER,REVOLUTION,Way::Both,Recognised::RimHeld,|x,y,p| {
        let (Surface::Cylinder(cy,r),Surface::Revolution(_,c)) = (x,y) else { return None };
        side_holding_rim(cy,*r,c,p.tol).map(Ssi::Curves)
    }),
    Form(PLANE,CYLINDER,Way::Both,Recognised::PlaneCylinder,|x,y,p| {
        let (Surface::Plane(pl),Surface::Cylinder(c,r)) = (x,y) else { return None };
        Some(Ssi::Curves(plane_cylinder(pl.z,dot(pl.z,pl.o),c,*r,p.tol)))
    }),
    Form(SPHERE,TORUS,Way::Both,Recognised::BallInTube,|x,y,p| {
        let (Surface::Sphere(sp,r),Surface::Torus(t,big,small)) = (x,y) else { return None };
        ball_in_tube(sp,*r,t,*big,*small,p.tol).map(|circle| Ssi::Curves(vec![circle]))
    }),
    Form(CYLINDER,TORUS,Way::Both,Recognised::TubeAlongTorus,|x,y,p| {
        let (Surface::Cylinder(cy,r),Surface::Torus(t,big,small)) = (x,y) else { return None };
        tube_along_torus(p.a,p.b,cy,*r,t,*big,*small,p.tol).map(Ssi::Curves)
    }),
    Form(TORUS,TORUS,Way::One,Recognised::ToriTouching,|x,y,p| {
        let (Surface::Torus(t,big,small),Surface::Torus(u,bog,smell)) = (x,y) else { return None };
        tori_touching(p.a,p.b,(t,*big,*small),(u,*bog,*smell),p.tol).map(Ssi::Curves)
    }),
    Form(PLANE,TORUS,Way::Both,Recognised::TorusMeridian,torus_meridian),
    Form(PLANE,CONE,Way::Both,Recognised::PlaneCone,plane_cone),
    Form(PLANE,EXTRUSION,Way::Both,Recognised::PlaneExtrusion,plane_extrusion),
    // two drafts of one curve, or a draft and a parallel of its curve swept along the pull
    Form(BLEND,DRAFTED,Way::Both,Recognised::Drafts,|x,y,p| crate::drafts::drafts_meeting(x,y,p.tol.length()).map(Ssi::Curves)),
    Form(EXTRUSION,ANY,Way::Both,Recognised::Extruded,|x,y,p| {
        let Surface::Extrusion(e,c) = x else { return None };
        extruded(e,c,y,p.tol).map(Ssi::Curves)
    }),
    // (two slid contours' cylinders read once, the first against the second)
    Form(EXTRUSION,TORUS,Way::One,Recognised::SlidTouch,|x,y,p| {
        let Surface::Extrusion(_,c) = x else { return None };
        slid_touch(c.defined::<crate::slid::Slid>()?,y,p.tol).map(Ssi::Curves)
    }),
    Form(EXTRUSION,ANY,Way::One,Recognised::SlidContour,|x,y,p| {
        let Surface::Extrusion(_,c) = x else { return None };
        slid_meeting(c.defined::<crate::slid::Slid>()?,y,p.tol).map(Ssi::Curves)
    }),
    // a flat face's wall, its rulings chords, cut by a plane in closed form (`wall_plane`)
    Form(PLANE,FAMILY,Way::Both,Recognised::WallPlane,|x,y,p| {
        let Surface::Plane(pl) = x else { return None };
        wall_plane(y.defined::<super::family::Sheet>()?,pl.z,dot(pl.z,pl.o),p.tol).map(Ssi::Curves)
    }),
    Form(PLANE,BSPLINE,Way::Both,Recognised::PlaneSheet,plane_sheet),
    Form(CYLINDER,CYLINDER,Way::One,Recognised::ParallelCylinders,parallel_cylinders),
    // parallel axes, a cone among them: touching along a line where their sections' circles touch
    // at every height — their radii running at one rate, or opposite rates, beside a fixed distance
    // between their axes (a frustum at an end pose, and the cone its generator turns into about an
    // axis along its own, #721 X6); traced otherwise
    Form(ROUND,ROUND,Way::One,Recognised::ParallelTouch,|x,y,p| {
        if norm(cross(x.frame().z,y.frame().z)) > part::PARALLEL { return None }
        Some(match parallel_touch(p.a,p.b,p.tol) { Some(line) => Ssi::Curves(vec![line]),None => Ssi::Traced })
    }),
    // two surfaces clear of one another, or resting on one another at a point alone, whose least
    // distance has a closed form: no curve (`apart`)
    Form(ANY,ANY,Way::One,Recognised::Apart,|_,_,p| {
        let touch = apart(p.a,p.b,p.tol)?;
        *p.rest = touch;
        Some(Ssi::Curves(vec![]))
    }),
    // two cylinders whose axes lean apart: of one radius with axes crossing, within the reach of the
    // singular case, two ellipses; else their loops, each point on both (`crossed_cylinders`)
    Form(CYLINDER,CYLINDER,Way::One,Recognised::CrossedCylinders,|_,_,p| crossed_cylinders(p.a,p.b,p.tol).map(Ssi::Curves)),
    Form(PLANE,REVOLUTION,Way::Both,Recognised::PlaneQuadric,|x,y,p| {
        let (Surface::Plane(pl),Surface::Revolution(rf,c)) = (x,y) else { return None };
        Some(match plane_quadric(pl,rf,c,p.tol) { Some(curves) => Ssi::Curves(curves),None => Ssi::Traced })
    }),
    // a ruled sheet one of whose rails lies in a plane: that rail, and the rulings where the other
    // crosses it
    Form(PLANE,BLEND,Way::Both,Recognised::RailInPlane,|x,y,p| {
        let Surface::Plane(pl) = x else { return None };
        rail_in_plane(pl,y.defined::<super::blend::Blend>()?,p.tol).map(Ssi::Curves)
    }),
    // a draft cut square to its pull, its section there, the curve's exact parallel; or by a plane
    // leaning to it, each ruling's one point
    Form(PLANE,BLEND,Way::Both,Recognised::DraftCut,|x,y,p| {
        let Surface::Plane(pl) = x else { return None };
        let draft = crate::drafts::Draft::of(y.defined::<super::blend::Blend>()?)?;
        let cut = draft.cut(pl.o,pl.z,p.tol.length()).or_else(|| draft.slanted(pl.o,pl.z))?;
        Some(Ssi::Curves(cut.into_iter().collect()))
    }),
    // (a section the closed forms do not read, carried round a cylinder about its axis: its paths)
    Form(BLEND,ANY,Way::One,Recognised::Screwed,|_,_,p| {
        let (a,b) = (p.a,p.b);
        Some(match screwed_meeting(a,b,p.tol).or_else(|| carried_round(a,b,p.tol)) {
            Some(curves) => Ssi::Curves(curves),
            None => Ssi::Traced,
        })
    }),
];

/// Two planes: the line of both through the point of both nearest the first's origin, none where
/// they are parallel.
fn planes(x: &Surface,y: &Surface,_: &mut Pair) -> Option<Ssi> {
    let (f,g) = (*x.frame(),*y.frame());
    let d = cross(f.z,g.z);
    if norm(d) <= part::PARALLEL { return Some(Ssi::Curves(vec![])) }
    let d = unit(d);
    // the point of both nearest f's origin: solve n1·x = h1, n2·x = h2, d·x = d·o
    let (h1,h2) = (dot(f.z,f.o),dot(g.z,g.o));
    let m = [f.z,g.z,d];
    let rhs = [h1,h2,dot(d,f.o)];
    let p = solve3(m,rhs);
    Some(Ssi::Curves(vec![Curve::Line {p,d}]))
}

/// One axis for both: a surface of revolution's, or a plane's normal through the other's — the
/// circles where their meridians cross.
fn coaxial(a: &Surface,b: &Surface,tol: Tol) -> Option<Ssi> {
    for (s,t) in [(a,b),(b,a)] {
        let Some((o,z)) = axis_of(s,t) else { continue };
        let (Some(ma),Some(mb)) = (meridian(s,o,z,tol),meridian(t,o,z,tol)) else { continue };
        let points = match (&ma,&mb) {
            // two spline meridians: where one crosses the other, unless they run together
            // (where they run together, read the other way round they would too: traced)
            (Meridian::Curve(sa,da,o,z),Meridian::Curve(sb,db,..)) => spline_spline((sa,*da),(sb,*db),*o,*z,tol)?,
            (Meridian::Curve(sp,d,o,z),m) | (m,Meridian::Curve(sp,d,o,z)) => spline_cross(sp,*d,*o,*z,m,tol),
            _ => {
                let Some(points) = cross2(ma,mb,tol) else { return Some(Ssi::Same) };
                points
            }
        };
        let mut out = Vec::new();
        for [rho,h] in points {
            // a circle of no radius is a point on the axis: a touch, not a curve
            if rho <= tol.length() { continue }
            out.push(Curve::Circle(Frame::about(add(o,scale(z,h)),z),rho));
        }
        return Some(Ssi::Curves(out))
    }
    None
}

/// A plane through a torus's axis: its meridian either side, two circles of the tube's radius about
/// the points `±|big|` across the axis — apart on a ring torus, touching on the axis on a horn,
/// crossing at the poles on a spindle, where each runs on across the axis into the lemon — as a
/// plane through a cone's axis holds its two generators (a turn's cap stands in such a plane, #996).
fn torus_meridian(x: &Surface,y: &Surface,p: &mut Pair) -> Option<Ssi> {
    let (Surface::Plane(pl),Surface::Torus(t,big,small)) = (x,y) else { return None };
    let tol = p.tol;
    if !(dot(pl.z,t.z).abs() <= part::PARALLEL && dot(pl.z,sub(t.o,pl.o)).abs() <= tol.length()) { return None }
    let w = unit(cross(pl.z,t.z));
    let sides: &[f64] = if big.abs() <= tol.length() { &[0.] } else { &[1.,-1.] };
    Some(Ssi::Curves(sides.iter().map(|&k| Curve::Circle(Frame::new(add(t.o,scale(w,k*big.abs())),pl.z,w),small.abs())).collect()))
}

/// A plane and a cone: the generator a plane through the apex at the cone's own lean touches it
/// along, the ellipse of a plane through no apex (`plane_cone_ellipse`), the generators a plane
/// through the apex holds (`plane_through_apex`), or a plane through the axis's two lines.
fn plane_cone(x: &Surface,y: &Surface,p: &mut Pair) -> Option<Ssi> {
    let (Surface::Plane(pl),Surface::Cone(c,r,half)) = (x,y) else { return None };
    let (pl,c,r,half,tol) = (*pl,*c,*r,*half,p.tol);
    let (sa,ca) = half.dsin_cos();
    // the generator through the cone's point at the radial direction `w`
    let line = |w: V| unit(add(scale(w,sa),scale(c.z,ca)));
    // a plane through the apex leaning to the axis by the cone's own half-angle touches it along
    // one generator, its meeting that line (twice over): the tangent line, where a swept face at an
    // end pose meets the cone its contact line turns into (#721 X6), or where a cone's ruling slid
    // sweeps its tangent plane. Judged by the gap, as a plane touching a cylinder is; a cone
    // narrowing along its axis (its half-angle below nothing) alike
    if sa.abs() > part::PARALLEL && ca > part::PARALLEL {
        let apex = cone_apex(&c,r,half);
        let lean = dot(pl.z,c.z).abs()-sa.abs();
        let radial = sub(pl.z,scale(c.z,dot(pl.z,c.z)));
        if dot(pl.z,sub(apex,pl.o)).abs() <= tol.length() && lean.abs() <= part::ALIGNED && norm(radial) > part::LENGTH_NOUGHT {
            let w = unit(radial);
            // of the two generators in the plane's normal's meridian, the one the plane holds
            let w = if dot(pl.z,line(w)).abs() <= dot(pl.z,line(scale(w,-1.))).abs() { w } else { scale(w,-1.) };
            return Some(Ssi::Curves(vec![Curve::Line {p:add(c.o,scale(w,r)),d:line(w)}]))
        }
    }
    if let Some(e) = plane_cone_ellipse(&pl,&c,r,half,tol) { return Some(Ssi::Curves(e)) }
    if dot(pl.z,c.z).abs() > part::PARALLEL || dot(pl.z,sub(c.o,pl.o)).abs() > tol.length() {
        // any other plane through the apex: the generators it holds
        return Some(plane_through_apex(&pl,&c,r,half,tol).map_or(Ssi::Traced,Ssi::Curves))
    }
    // a plane through the axis: the two lines through the apex, its meridian either side
    let w = unit(cross(pl.z,c.z));
    Some(Ssi::Curves([w,scale(w,-1.)].into_iter().map(|w| Curve::Line {p:add(c.o,scale(w,r)),d:line(w)}).collect()))
}

/// A plane the sweep crosses — square to it, or at a slant meeting each generator at `SHALLOW` or
/// more: the swept curve's points carried along the sweep onto it, which is affine (a translation
/// where square), so a B-spline's poles carried are the meeting's, its knots and weights kept — a
/// rational curve (an ellipse's rim) stays the curve the plane cuts — and a line's image a line;
/// any other curve only where the plane is square (a circle's slanted image is an ellipse: traced).
fn plane_extrusion(x: &Surface,y: &Surface,_: &mut Pair) -> Option<Ssi> {
    let (Surface::Plane(pl),Surface::Extrusion(e,c)) = (x,y) else { return None };
    if !(norm(cross(pl.z,e.z)) <= part::PARALLEL || matches!(**c,Curve::BSpline(_) | Curve::Line {..}) && dot(pl.z,e.z).abs() >= SHALLOW) {
        return None
    }
    let square = norm(cross(pl.z,e.z)) <= part::PARALLEL;
    let lift = |p: V| add(p,scale(e.z,dot(pl.z,sub(pl.o,p))/dot(pl.z,e.z)));
    Some(match &**c {
        Curve::BSpline(sp) => Ssi::Curves(vec![Curve::BSpline(std::sync::Arc::new(((**sp).clone()).with_poles(sp.poles.iter().map(|&p| lift(p)).collect())))]),
        Curve::Line {p,d} => Ssi::Curves(vec![Curve::Line {p:lift(*p),d:if square { *d } else { unit(sub(lift(add(*p,*d)),lift(*p))) }}]),
        Curve::Circle(fr,r) => Ssi::Curves(vec![Curve::Circle(Frame::new(lift(fr.o),fr.z,fr.x),*r)]),
        // a slid torus's contour (#805) carried along the slide onto the plane
        Curve::Defined(d) if let Some(h) = d.of::<crate::slid::Slid>() => Ssi::Curves(vec![h.at(lift(h.frame.o),h.contour).curve()]),
        // a curve lying in a plane square to the sweep (a point's path under turns and slides,
        // #721 F1d), carried onto the plane with its plane
        Curve::Defined(d) if let Some(f) = d.flat() && norm(cross(f.z,e.z)) <= part::PARALLEL =>
            Ssi::Curves(vec![d.moved(&Rigid {t:sub(lift(f.o),f.o),..Rigid::identity()})]),
        _ => Ssi::Traced,
    })
}

/// A plane and a sheet one linear span across, its second row its first moved by one step `d` (a
/// curve swept along a line, as a generating sweep's sheet is), the step crossing the plane: the
/// first row's curve carried along the step onto the plane, exactly (the carrying is affine, so its
/// poles carried are the curve's) — where every pole lands within the sheet's span, nothing where
/// none does, and traced where they part. A net whose height over the plane runs with `v` alone, a
/// section carried up a helix (#826), is cut along one iso line (`level_iso`).
fn plane_sheet(x: &Surface,y: &Surface,p: &mut Pair) -> Option<Ssi> {
    let (Surface::Plane(pl),Surface::BSpline(_,net)) = (x,y) else { return None };
    let tol = p.tol;
    if let Some(cut) = level_iso(net,pl,tol) { return Some(cut) }
    if net.dv != 1 || net.poles[0].len() != 2 || net.weights.is_some() { return Some(Ssi::Traced) }
    let d = sub(net.poles[0][1],net.poles[0][0]);
    let along = dot(pl.z,d);
    if net.poles.iter().any(|r| norm(sub(sub(r[1],r[0]),d)) > tol.length()) || !(along.abs() > part::PART*norm(d)) { return Some(Ssi::Traced) }
    let steps: Vec<f64> = net.poles.iter().map(|r| dot(pl.z,sub(pl.o,r[0]))/along).collect();
    let slack = tol.length()/norm(d);
    if steps.iter().all(|&s| s < -slack) || steps.iter().all(|&s| s > 1.+slack) { return Some(Ssi::Curves(vec![])) }
    if steps.iter().any(|&s| !(-slack..=1.+slack).contains(&s)) { return Some(Ssi::Traced) }
    Some(match super::nurbs::BSpline::new(net.du,net.uknots.clone(),net.poles.iter().zip(&steps).map(|(r,&s)| add(r[0],scale(d,s))).collect()) {
        Ok(c) => Ssi::Curves(vec![Curve::BSpline(std::sync::Arc::new(c))]),
        Err(_) => Ssi::Traced,
    })
}

/// Two cylinders whose axes are parallel: the sections' circles meet in the lines' feet; touching
/// (a fillet's face on the face it rolls against), one line, judged by how far apart the surfaces
/// stand (`Touch::Gap`).
fn parallel_cylinders(x: &Surface,y: &Surface,p: &mut Pair) -> Option<Ssi> {
    let (Surface::Cylinder(f,r),Surface::Cylinder(g,s)) = (x,y) else { return None };
    if norm(cross(f.z,g.z)) > part::PARALLEL { return None }
    let w = sub(g.o,f.o);
    let w = sub(w,scale(f.z,dot(w,f.z)));
    let (a,h) = match plane2::circles(norm(w),*r,*s,plane2::Touch::Gap(p.tol.on_curve())) {
        plane2::Circles::Same | plane2::Circles::Miss => return Some(Ssi::Curves(vec![])),
        plane2::Circles::Touch(a) => (a,None),
        plane2::Circles::Cross(a,h) => (a,Some(h)),
    };
    let u = unit(w);
    let v = cross(f.z,u);
    let m = add(f.o,scale(u,a));
    let Some(h) = h else { return Some(Ssi::Curves(vec![Curve::Line {p:m,d:f.z}])) };
    Some(Ssi::Curves(vec![Curve::Line {p:add(m,scale(v,h)),d:f.z},Curve::Line {p:sub(m,scale(v,h)),d:f.z}]))
}

/// **A ruled sheet meeting a plane its rail lies in**: a `Blend` carried along a line,
/// `S(u, v) = (1 − v) A(u) + v (B(u) + δ)`, read across a plane `n·x = h` is
/// `(1 − v) α(u) + v β(u)` with `α`, `β` the rails' heights over it; where `α` is nothing all along
/// (the rail `A` lies in the plane: a face's edge, the wall it sweeps standing on the face's plane)
/// that is `v β(u)`, so the meeting is exactly the rail and the rulings at the roots of `β`, and
/// alike for `B` where `δ` is nothing.  Traced, the rail was fitted, its ends a few millionths off
/// the vertices it runs between, and the plane's pieces did not close (brep-bench's
/// offset/slant-cut-cylinder-grown-by-four: the slant top against its side's sweep).  `None` where
/// neither rail lies in the plane, or both do (the sheet is the plane's, or meets it so).
fn rail_in_plane(pl: &Frame,bl: &super::blend::Blend,tol: Tol) -> Option<Vec<Curve>> {
    let Carry::Line {delta} = bl.carry else { return None };
    let n = unit(pl.z);
    let h = dot(n,pl.o);
    const STEPS: usize = 256;
    let a_at = |u: f64| bl.a.point(bl.ta[0]+u*(bl.ta[1]-bl.ta[0]));
    let b_at = |u: f64| add(bl.b.point(bl.tb[0]+u*(bl.tb[1]-bl.tb[0])),delta);
    let height = |p: V| dot(n,p)-h;
    let lies = |rail: &dyn Fn(f64) -> V| (0..=STEPS).all(|k| height(rail(k as f64/STEPS as f64)).abs() <= tol.length());
    let (on_a,on_b) = (lies(&a_at),norm(delta) == 0. && lies(&b_at));
    let (rail,other,curve): (&dyn Fn(f64) -> V,&dyn Fn(f64) -> V,&Curve) = match (on_a,on_b) {
        (true,false) => (&a_at,&b_at,&bl.a),
        (false,true) => (&b_at,&a_at,&bl.b),
        _ => return None,
    };
    let mut out = vec![curve.clone()];
    // the rulings: where the other rail crosses the plane, each crossing halved to the bit
    let ruling = |u: f64| -> Option<Curve> {
        let (p,q) = (rail(u),other(u));
        let d = sub(q,p);
        (norm(d) > tol.length()).then(|| Curve::Line {p,d:unit(d)})
    };
    let f = |u: f64| height(other(u));
    let ends = if bl.closed { STEPS } else { STEPS+1 };
    let mut last = f(0.);
    if last == 0. && !bl.closed { out.extend(ruling(0.)); }
    for k in 1..ends {
        let u = k as f64/STEPS as f64;
        let y = f(u);
        if y == 0. { out.extend(ruling(u)); }
        else if last != 0. && (last < 0.) != (y < 0.) {
            let below = last < 0.;
            let (lo,hi) = crate::util::roots::bisect((k-1) as f64/STEPS as f64,u,|a,b| 0.5*(a+b),|a,b| a < 0.5*(a+b) && 0.5*(a+b) < b,
                |m| (f(m) < 0.) == below);
            out.extend(ruling(0.5*(lo+hi)));
        }
        last = y;
    }
    Some(out)
}

/// **A leaning round face at a pose of a turn, against the surface its own contact turns into**
/// (#780 C3): a cylinder or a cone that is the contact's face (`turned::Contact`) turned by some
/// `θ` about the turn's axis — the same axis line turned, radius and half-angle — touches the
/// surface of revolution of its contact's meridian along that contact turned by `θ`, exactly
/// (`Turned::posed`): the curve where, at that pose, the face's normal is square to the turn's
/// velocity, which is where its slice at each height reaches as far from the axis as the meridian
/// does (or as near). Held only where the face stands on one side of the surface wherever both
/// reach — read over a grid of the face's surface across the meridian's heights, each point's
/// radius against the meridian's at its height — so the touch is all they share; else none, and the
/// two are traced. (Traced, the touch along a curve came apart in two where nothing parted it, and
/// a face holding it had a hole in no piece.)
pub(crate) fn own_contact(s: &Surface,c: &Curve,tol: Tol) -> Option<Vec<Curve>> {
    use crate::turned::{Jet,Turned};
    let Some(t) = c.defined::<Turned>() else { return None };
    if t.posed { return None }
    let (g,Some(k)) = (t.frame,t.contact()) else { return None };
    let (f,r,tan) = match *s {
        Surface::Cylinder(f,r) => (f,r.abs(),0.),
        Surface::Cone(f,r,half) => { let (sa,ca) = half.dsin_cos(); (f,r,sa/ca) }
        _ => return None,
    };
    // the face's axis in the turn's frame, its radius at its origin, and its rate along the axis
    let (o,mut a,mut tan) = (g.local(f.o),g.dir_local(unit(f.z)),tan);
    if (a[2] < 0.) != (k.a[2] < 0.) { a = a.map(|x| -x); tan = -tan; }
    let tan_k = k.sa/k.ca;
    if (a[2]-k.a[2]).abs() > part::ALIGNED || (tan-tan_k).abs() > part::ALIGNED { return None }
    // the pose: the turn about the axis carrying the contact's axis onto the face's
    let pose = Rigid::turn([0.;3],[0.,0.,1.],a[1].datan2(a[0])-k.a[1].datan2(k.a[0]));
    let (o_k,a_k) = (pose.point(k.o),pose.vector(k.a));
    if norm(sub(a,a_k)) > part::ALIGNED || norm(cross(sub(o,o_k),a)) > tol.length() { return None }
    // the radius at the contact's origin, read along the face
    let along = dot(sub(o_k,o),a);
    if (r+along*tan-k.r).abs() > tol.length() { return None }
    // the meridian's heights, and its radius at a height (it climbs: its root along it)
    let [v0,v1] = t.span;
    let z_of = |v: f64| k.meridian(Jet::at(v))[1].v;
    let (za,zb) = (z_of(v0),z_of(v1));
    let (zlo,zhi) = (za.min(zb),za.max(zb));
    let rho_at = |z: f64| -> f64 {
        let v = crate::util::roots::bracketed_root(|v| Some(z_of(v)-z),v0,za-z,v1,zb-z,part::BRACKETED*(v1-v0).abs());
        k.meridian(Jet::at(v))[0].v
    };
    // the face's surface over the heights the meridian spans: its rings along the axis by their
    // centres' heights, a radius further each way
    let reach = k.r.abs()+(v1-v0).abs()*k.sa.abs()+1.;
    let (h0,h1) = ((zlo-reach-o[2])/a[2],(zhi+reach-o[2])/a[2]);
    let (h0,h1) = (h0.min(h1),h0.max(h1));
    let (x,y) = crate::util::space::across(a);
    let size = norm(o)+reach;
    let mut sides = (false,false);
    for i in 0..=48 {
        let h = h0+(h1-h0)*i as f64/48.;
        let radius = r+h*tan;
        if radius < 0. { continue }
        for j in 0..48 {
            let (su,cu) = (j as f64*std::f64::consts::TAU/48.).dsin_cos();
            let p = add(add(o,scale(a,h)),add(scale(x,radius*cu),scale(y,radius*su)));
            if p[2] <= zlo || p[2] >= zhi { continue }
            let gap = p[0].dhypot(p[1])-rho_at(p[2]);
            if gap > SIDE*size { sides.0 = true } else if gap < -SIDE*size { sides.1 = true }
        }
    }
    if sides.0 && sides.1 { return None }
    // posed: the contact itself, read in the turn's frame turned by the pose
    let frame = Frame {o:g.o,x:g.dir(pose.vector([1.,0.,0.])),y:g.dir(pose.vector([0.,1.,0.])),z:g.z};
    Some(vec![Turned::of(frame,t.source,t.span,true).curve()])
}

/// **A plane against the surface of revolution of a round face's contact** (#780 L2), exactly:
/// its cut, read round the angle `τ` where `cos(ψ − ψₙ) = C(v) = −cos τ` (`turned::Section`). None
/// where `C` is not proved to run one way over the meridian's span, or the plane is all but level
/// (read as meridians are): traced.
fn plane_contact_section(pl: &Frame,c: &Curve) -> Option<Vec<Curve>> {
    let Some(t) = c.defined::<crate::turned::Turned>() else { return None };
    let (Some(of),false) = (t.contact(),t.posed) else { return None };
    let g = t.frame;
    let n = g.dir_local(unit(pl.z));
    let (k,spans) = crate::turned::Section::new(of,n,dot(n,g.local(pl.o)),t.span)?;
    Some(spans.into_iter().map(|span| crate::turned::Turned::of(g,
        crate::turned::Source::Section(k),span,true).curve()).collect())
}

/// **A cylinder holding a sharp circle's ring at some pose of the turn** (#780 L2: a flat-ended
/// tool's side at an end pose, its rim on the ring that rim turns into), against that ring,
/// exactly: the circle itself, and the loop where the side crosses the ring off it
/// (`turned::Crossing`), which crosses the circle where the side's contact reaches the rim. None
/// where the cylinder holds no turned copy of the circle (its axis the circle's normal turned about
/// the turn's axis, through its centre, of its radius), or the loop is not one `Crossing` reads.
pub(crate) fn side_holding_rim(cy: &Frame,radius: f64,c: &Curve,tol: Tol) -> Option<Vec<Curve>> {
    let Some(t) = c.defined::<crate::turned::Turned>() else { return None };
    let crate::turned::Source::Rim(rim) = t.source else { return None };
    if t.posed { return None }
    let g = t.frame;
    let looped = crate::turned::Crossing::held(&rim,g.dir_local(unit(cy.z)),g.local(cy.o),radius,tol.length())?;
    Some(vec![Curve::Circle(Frame::about(g.at(looped.c),g.dir(looped.a)),rim.r),
        crate::turned::Turned::of(g,crate::turned::Source::Crossing(looped),
            [0.,std::f64::consts::TAU],true).curve()])
}

/// **A plane holding a sharp circle's ring at some pose of the turn** (#780 L2: a flat end at an end
/// pose, its rim on the ring that rim turns into), against that ring, exactly: two circles of the
/// circle's radius. Measured from the turn's origin, at `c + q` of the plane (`q` in the posed
/// circle's own frame `e₁, e₂` about its centre `c`), `(|x|², z) = m + L q + (D, 0)`, `L = [[2 c·e₁,
/// 2 c·e₂], [e₁_z, e₂_z]]` and `D = |q|² − r²` the circle's power, while the ring is `m + L q` over
/// `|q| = r`: so the plane's point is on the ring where `|q + D k|² = r²`, `k = L⁻¹ (1, 0)` —
/// `D (1 + 2 q·k + D |k|²) = 0`, the circle itself (`D = 0`) and `|q + k/|k|²|² = r²`, a second
/// circle of the same radius. None where the plane holds no turned copy of the circle (its normal
/// the circle's turned about the axis, its centre on it), or `L` cannot be inverted.
pub(crate) fn plane_holding_rim(pl: &Frame,c: &Curve,tol: Tol) -> Option<Vec<Curve>> {
    let Some(t) = c.defined::<crate::turned::Turned>() else { return None };
    let crate::turned::Source::Rim(rim) = t.source else { return None };
    if t.posed { return None }
    let g = t.frame;
    let (o,e1,e2) = rim.posed(g.dir_local(unit(pl.z))).into_iter().find(|&(o,..)| dot(sub(g.at(o),pl.o),unit(pl.z)).abs() <= tol.length())?;
    // k = L⁻¹ (1, 0), the first column of the inverse
    let inv = crate::turned::rim_inverse(o,e1,e2,part::ROUNDED*(1.+norm(o)))?;
    let k = [inv[0][0],inv[1][0]];
    let kk = k[0]*k[0]+k[1]*k[1];
    let other = sub(o,add(scale(e1,k[0]/kk),scale(e2,k[1]/kk)));
    let n = g.dir(cross(e1,e2));
    Some([o,other].iter().map(|&q| Curve::Circle(Frame::about(g.at(q),n),rim.r)).collect())
}

/// **A plane cutting every generator of a cone, in an ellipse** (#780 C3: a leaning frustum cut by
/// a level plane, at an end pose of a turn), exactly. With the apex `A`, the axis `k` and the
/// half-angle `α`, a point `A + w` is on the cone where `(w·k)² = cos²α |w|²`; on the plane `A + d n
/// + u e + v (n × e)`, `e` the axis's shadow on it (`k = (n·k) n + κ e`), that is `(c² − κ²) (u −
/// u₀)² + c² v² = d² c² s² / (c² − κ²)`, `u₀ = d (n·k) κ / (c² − κ²)`, `c, s` the half-angle's cosine
/// and sine — an ellipse about `A + d n + u₀ e` of radii `|d| c s / (c² − κ²)` along `e` and
/// `|d| s / √(c² − κ²)` across it, wherever the plane leans to the axis less than the generators do
/// (`κ < c`) — and nothing where that ellipse is on the nappe the surface is not (the cone's points
/// stand from the apex along its axis the way its half-angle opens). None for a plane through the
/// apex, along the axis's square (a circle, read as a meridian's), or cutting a generator nowhere
/// or once (a hyperbola, a parabola).
fn plane_cone_ellipse(pl: &Frame,c: &Frame,r: f64,half: f64,tol: Tol) -> Option<Vec<Curve>> {
    let (sa,ca) = half.dsin_cos();
    if !(sa.abs() > part::ALIGNED) { return None }
    let k = unit(c.z);
    let apex = sub(c.o,scale(k,r*ca/sa));
    let n = unit(pl.z);
    let nk = dot(n,k);
    let shadow = sub(k,scale(n,nk));
    let kappa = norm(shadow);
    let cc = ca*ca;
    let a2 = cc-kappa*kappa;
    // (square to the axis: a circle, read elsewhere; leaning as far as a generator or past it: an
    // open conic)
    if kappa <= part::ALIGNED || !(a2 > part::ALIGNED) { return None }
    let d = dot(sub(pl.o,apex),n);
    if d.abs() <= tol.length() { return None }
    let e = scale(shadow,1./kappa);
    let u0 = d*nk*kappa/a2;
    let centre = add(apex,add(scale(n,d),scale(e,u0)));
    if dot(sub(centre,apex),k)*sa*ca < 0. { return Some(vec![]) }
    let (big,small) = (d.abs()*ca.abs()*sa.abs()/a2,d.abs()*sa.abs()/a2.sqrt());
    Some(vec![Curve::Ellipse(Frame::new(centre,n,e),big,small)])
}

/// **A torus at a pose of a slide against its contour's cylinder** (#805, the first case
/// `slid_meeting` names): of the same axis's way, radii and centre on the cylinder's line along the
/// slide, it touches it along its contact there (`Slid::at`).
fn slid_touch(h: &crate::slid::Slid,s: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let Surface::Torus(t,big,small) = *s else { return None };
    if !h.contour { return None }
    let (d,k) = (h.slide(),h.contact);
    (norm(cross(t.z,h.frame.z)) <= part::ALIGNED && (big.abs()-k.big).abs() <= tol.length() && (small.abs()-k.small).abs() <= tol.length()
        && norm(cross(sub(t.o,h.frame.o),d)) <= tol.length())
        .then(|| vec![h.at(t.o,false).curve()])
}

/// **A slid torus's contour cylinder against a surface** (#805: `slid::Slid`, a contact of a torus
/// slid at a lean to its axis swept along the slide), in closed form where it has one:
/// - **the torus at a pose of the slide** — the same axis's way, radii and centre on the cylinder's
///   line along the slide — touches it along its contact there (`Slid::at`), and nowhere else:
///   short of the fold, each line along the slide through a contact point meets the torus at that
///   point alone (`Slid::meets_again`, which the closed class proves before it builds) — its own
///   row, `slid_touch`, read before this one;
/// - **a plane along the slide** meets it in the lines along the slide through where the contour
///   crosses the plane's trace, the crossings isolated with the contour's jets bounded in
///   outward intervals (`util::isolate`); none where the plane may touch it (left to be traced);
/// - **a plane leaning to the slide** meets it in the contour carried along the slide onto the
///   plane, an affine image of it (`affine::MappedCurve`, the shear along the slide that holds the
///   contour's plane to the plane);
/// - **another contour's cylinder along the same slide** meets it nowhere where their contours
///   stand apart in the plane square to the slide, by more than either's chords' sag (two
///   contours of one ring: the outline and the outline of its hole).
///
/// None for any other surface, or where these do not settle it: traced.
fn slid_meeting(h: &crate::slid::Slid,s: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    use crate::slid::Slid;
    use crate::turned::Exact;
    if !h.contour { return None }
    let d = h.slide();
    let g = s.frame();
    match *s {
        Surface::Plane(_) if dot(g.z,d).abs() <= part::PARALLEL => {
            let found = h.crossings(g.o,g.z,&|t| s.implicit(h.d2(t).0).abs() <= tol.length()).ok()?;
            if found.iter().any(|r| r.touch) { return None }
            Some(found.into_iter().map(|r| Curve::Line {p:h.d2(r.at).0,d}).collect())
        }
        Surface::Plane(_) => {
            // the shear along the slide carrying the contour's plane onto this one: `x ↦ x + d ((p₀ −
            // x)·n / (d·n) + (x − o)·d)`, the identity along the slide
            let (n,p0,o) = (g.z,g.o,h.frame.o);
            let dn = dot(d,n);
            let k = sub(d,scale(n,1./dn));
            let m: [[f64;3];3] = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1. } else { 0. }+d[i]*k[j]));
            let shear = crate::affine::Affine::new(m,scale(d,dot(p0,n)/dn-dot(o,d))).ok()?;
            Some(vec![Curve::Affine(std::sync::Arc::new(crate::affine::MappedCurve::new(shear,(*h).curve(),[1.,0.])))])
        }
        Surface::Extrusion(_,ref c) => {
            let Some(k) = c.defined::<Slid>() else { return None };
            if !k.contour || norm(cross(k.slide(),d)) > part::PARALLEL { return None }
            // each contour's points in the plane square to the slide, and its chords' sag
            let flat = |x: V| sub(x,scale(d,dot(x,d)));
            let read = |c: &Slid| -> (Vec<V>,f64) {
                let [a,b] = c.span;
                let pts: Vec<V> = (0..=256).map(|i| flat(c.d2(a+(b-a)*i as f64/256.).0)).collect();
                let step = (b-a).abs()/256.;
                let bend = (0..=16).map(|i| norm(c.d2(a+(b-a)*i as f64/16.).2)).fold(0.,f64::max);
                (pts,step*step*bend/8.)
            };
            let ((p,sp),(q,sq)) = (read(h),read(k));
            let apart = p.windows(2).flat_map(|u| q.windows(2).map(move |w| crate::util::space::segments_distance(u[0],u[1],w[0],w[1]))).fold(f64::INFINITY,f64::min);
            (apart > sp+sq+tol.length()).then(Vec::new)
        }
        _ => None,
    }
}

/// **A ball within a torus's tube touching it round a meridian**: centred on the tube's middle
/// circle and of the tube's radius, the ball is one of those the torus is the envelope of, within
/// its solid and touching it only round the tube's circle through its centre (a ball at an end pose
/// of a turn, and the torus its great circle turns into, #721 X6). None for any other ball.
fn ball_in_tube(sp: &Frame,r: f64,t: &Frame,big: f64,small: f64,tol: Tol) -> Option<Curve> {
    let z = unit(t.z);
    let rel = sub(sp.o,t.o);
    let w = sub(rel,scale(z,dot(rel,z)));
    let rho = norm(w);
    if dot(rel,z).abs() > tol.length() || (rho-big.abs()).abs() > tol.length() || (r.abs()-small.abs()).abs() > tol.length() || rho <= tol.length() { return None }
    let w = scale(w,1./rho);
    Some(Curve::Circle(Frame::new(sp.o,cross(z,w),w),r.abs()))
}

/// **A cylinder touching a torus round a meridian**: of the tube's radius, its axis through a point
/// of the tube's middle circle along that circle's tangent there, the cylinder is the ball there
/// carried along the tangent, and touches the torus round the meridian through that point (a torus
/// at an end pose of a slide square to its axis, and the cylinder its meridian sweeps, #721 X6; the
/// torus a bull nose's corner turns into, and the cylinder the same corner slid into the turn
/// sweeps, #880 K1) — and crosses it beside the meridian, where the middle circle bends away from
/// the tangent. At the height `h` across the tube the cylinder is two lines along the tangent `a`,
/// `±q` off the axis along the way `w` from the torus's axis (`q = √(r² − h²)`), and the torus two
/// circles of radii `R ± q`: the line `−q` off meets the circle `R + q` where
/// `(R − q)² + s² = (R + q)²`, `s = ±2√(Rq)` along the tangent, and no other pair but the touching
/// ones meets. So the crossing is two curves, `c + (R − q) w ± 2√(Rq) a + h z`, each from the
/// meridian's lowest point to its highest, exactly on both, laid through its points with their
/// ends there. A spindle's outer sheet has both; its lemon (`R < 0`) has the circle `q − R` alone,
/// which the line `−q` off touches at the meridian, and no crossing. (A turn's ring torus beside the
/// slide into it, the crossing left out, parted the cells inside the slide's corner from those
/// beside it nowhere: a 0.35 too much at each join of a bull nose's slide and turn.) The meridian and the crossing, or none for any other cylinder.
#[allow(clippy::too_many_arguments)]
fn tube_along_torus(sa: &Surface,sb: &Surface,cy: &Frame,r: f64,t: &Frame,big: f64,small: f64,tol: Tol) -> Option<Vec<Curve>> {
    let (z,a) = (unit(t.z),unit(cy.z));
    if (r.abs()-small.abs()).abs() > tol.length() || dot(a,z).abs() > part::ALIGNED { return None }
    // where the cylinder's axis passes nearest the torus's centre
    let foot = add(cy.o,scale(a,dot(sub(t.o,cy.o),a)));
    let rel = sub(foot,t.o);
    if dot(rel,z).abs() > tol.length() || (norm(rel)-big.abs()).abs() > tol.length() || dot(unit(rel),a).abs() > part::ALIGNED { return None }
    let (rr,big,lemon) = (small.abs(),big.abs(),big < 0.);
    let w = unit(sub(rel,scale(z,dot(rel,z))));
    let along = unit(cross(z,w));
    let mut out = vec![Curve::Circle(Frame::new(foot,a,unit(rel)),r.abs())];
    // (a spindle torus's lemon is at each level the one circle of radius `q − R`, which the line `−q`
    // off touches at the meridian and the other never reaches: nothing crosses there)
    if lemon { return Some(out) }
    // the crossing's points over the angle `φ` round the meridian from its lowest point (`h = −r cos φ`),
    // drawn in toward both ends, where `s` parts as `√φ`
    const N: usize = 512;
    const DEEP: i32 = 40;
    let mut phis: Vec<f64> = (0..=N).map(|k| std::f64::consts::PI*k as f64/N as f64).collect();
    for j in 1..DEEP {
        let f = std::f64::consts::PI/N as f64*0.5f64.dpowi(j);
        phis.extend([f,std::f64::consts::PI-f]);
    }
    phis.sort_by(f64::total_cmp);
    phis.dedup();
    for side in [1.,-1.] {
        let pts: Vec<V> = phis.iter().map(|&phi| {
            let (sp,cp) = phi.dsin_cos();
            let (h,q) = (-rr*cp,(rr*sp).max(0.));
            add(add(t.o,scale(z,h)),add(scale(w,big-q),scale(along,side*2.*(big*q).sqrt())))
        }).collect();
        out.push(Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(sa.clone(),sb.clone(),pts,false))));
    }
    Some(out)
}

/// **Two tori touching round a meridian** (#721 F2c5: a torus at an end pose of a turn about an axis
/// along its own, and the torus a meridian of it in the plane through both axes turns into): their
/// axes along one another, their middle circles at one height and touching, their tubes of one
/// radius. They touch round the meridian through the point the middle circles touch at, and cross
/// beside it: in each level `h` across the tube each is two circles about its own axis, of radii
/// `R ± √(r² − h²)`, and of the four pairs, two touch at that meridian's points and one crosses where
/// `A cos θ + B sin θ = C(h)` (`branches`, the first's circle's angle `θ`), its two roots joining
/// where they turn. The meridian and the crossing's branches, or none for any other two tori.
fn tori_touching(a: &Surface,b: &Surface,(t,big,small): (&Frame,f64,f64),(u,bog,smell): (&Frame,f64,f64),tol: Tol) -> Option<Vec<Curve>> {
    let z = unit(t.z);
    let (r,big,bog,lemons) = (small.abs(),big.abs(),bog.abs(),[big < 0.,bog < 0.]);
    if norm(cross(z,u.z)) > part::PARALLEL || (r-smell.abs()).abs() > tol.length() || dot(sub(u.o,t.o),z).abs() > tol.length() { return None }
    let d = sub(u.o,t.o);
    let d = sub(d,scale(z,dot(d,z)));
    let gap = norm(d);
    if gap <= tol.length() || ((gap-(big+bog)).abs() > tol.length() && (gap-(big-bog).abs()).abs() > tol.length()) { return None }
    // where the middle circles touch, on the line of their centres
    let w = scale(d,1./gap);
    let m = [add(t.o,scale(w,big)),sub(t.o,scale(w,big))].into_iter()
        .find(|&m| (norm(sub(sub(m,u.o),scale(z,dot(sub(m,u.o),z))))-bog).abs() <= tol.both())?;
    let mut out = vec![Curve::Circle(Frame::new(m,cross(z,w),w),r)];
    let (x,y) = (t.x,cross(z,t.x));
    let level = |v: f64| { let h = r*(2.*v-1.); (h,(r*r-h*h).max(0.).sqrt()) };
    // **the touch as it was read, kept** (#880 K1): the middle circles touch — their gap within
    // `tol` of `|R − S|` or `R + S` — so the crossing is read with the gap that touch says, the
    // middle circles' own, not the one the centres' last bits give. Each level's circles, of radii
    // `r₁ = R ± q` and `r₂ = S ± q`, cross where `A cos θ + B sin θ = C`, `ρ = √(A² + B²) = 2 r₁ g`,
    // and `C = r₂² − g² − r₁²` is written as `∓ρ` and what the touch leaves of it, a product with
    // a factor `(s₂ ∓ s₁) q` read exactly — so at the tube's top and bottom (`q = 0`), where the
    // crossing runs into the touch, `|C| = ρ` to the last bit and the crossing's branches end at
    // the meridian's points there, the sheet's edge. (Written as the difference of the squares, the
    // centres four ulps off the touch — a tool at a pose turned by 2 rad — left `|C|` past `ρ` by
    // a dozen ulps at `q = 0`, the branches' two roots joined short of the edge into one loop
    // closed by a chord 2e-4 from the meridian, and the torus at the turn's end pose, met by the
    // torus its meridian turns into, parted from it nowhere there: the cell inside the turned
    // torus ran on past the end pose all round the turn, kept.)
    let (inside,g) = if (gap-(big+bog)).abs() <= tol.length() { (false,big+bog) } else { (true,(big-bog).abs()) };
    let d = scale(w,g);
    for (s1,s2) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
        let (r1,r2) = (big+s1*r,bog+s2*r);
        if ((r1-r2).abs()-gap).abs() <= tol.length() || (r1+r2-gap).abs() <= tol.length() { continue }
        // (a spindle torus's lemon has no circle `R + q`, and its circles `R − q` are the lemon's where
        // `q > R` and its outer sheet's where not: a crossing on one of those is left to the march)
        if (lemons[0] && s1 > 0.) || (lemons[1] && s2 > 0.) { continue }
        if (lemons[0] && s1 < 0.) || (lemons[1] && s2 < 0.) { return None }
        let coefficients = |v: f64| {
            let (_,q) = level(v);
            let (r1,r2) = (big+s1*q,bog+s2*q);
            // `C = ±2 r₁ g + (r₂ − r₁ ∓ g)(r₂ + r₁ ± g)`, the first factor's touch part exactly
            // nothing: `S = R + g` inside about a larger, `S = R − g` inside a larger, `S = g − R`
            // apart
            let c = if inside && bog >= big { 2.*r1*g+(s2-s1)*q*(r2+r1+g) }
                else if inside { -2.*r1*g+(s2-s1)*q*(r2+r1-g) }
                else { -2.*r1*g+(s1+s2)*q*(r2-r1+g) };
            (-2.*r1*dot(d,x),-2.*r1*dot(d,y),c)
        };
        let point = |th: f64,v: f64| {
            let (h,q) = level(v);
            let (sn,cs) = th.dsin_cos();
            add(add(t.o,scale(z,h)),scale(add(scale(x,cs),scale(y,sn)),big+s1*q))
        };
        out.extend(circle_branches(&coefficients,&[],&point,&|pts,closed| Curve::Traced(std::sync::Arc::new(
            super::geom::Traced::new(a.clone(),b.clone(),pts,closed)))));
    }
    Some(out)
}

/// The radius of a cylinder or a cone at height `h` along its own axis from its frame's origin.
fn radius_at(s: &Surface,h: f64) -> Option<f64> {
    match *s {
        Surface::Cylinder(_,r) => Some(r.abs()),
        Surface::Cone(_,r,half) => { let (sa,ca) = half.dsin_cos(); (ca > part::PARALLEL).then(|| r+h*sa/ca) }
        _ => None,
    }
}

/// **Two surfaces meet in no curve where they stand clear of one another, or rest on one another
/// at a point alone** (#994): where their least distance — signed, less than nothing where they
/// cross — is more than `tol`, they are clear; within `tol` either way, they meet at most about
/// the pair of points it is reached at, and the touch there is their whole meeting where it is
/// alone by the one rule an arrangement reads a resting touch by (`touch` definite, and
/// `alone_over`: its higher orders keep it so over the radius within which the two stand nearer
/// parallel than a trace can follow); past `tol` into one another they cross, and are read on.
/// What decides is the geometry any two surfaces have — their least distance, and how the set
/// within the tolerance of the touch spreads — read at the point a closed form of that distance
/// gives (`least`), the one thing that is kind by kind. So a rod resting across another, a ball
/// on a cylinder or a torus or inside either, and a ring resting on a plane aslant meet in no
/// curve and are never traced; and where the set within `tol` of the touch reaches out along a
/// stretch — two rods leaning under `SHALLOW / √2` (at a lean `θ` the touch's radius is
/// `2 SHALLOW (r + s) / sin² θ` and the rods part only linearly past `(r + s) / sin θ`, slower
/// than its second order says from `2√2 (r + s) / sin θ` on), a ball a hair off a tube's axis, a
/// ring all but level on a plane — it is not, and the meeting is read as a touch along a curve.
/// `Some` where they meet in no curve, with the point they rest on one another at where they do
/// (on the first of `least`'s order, within `tol` of the other); `None` where they are read on.
fn apart(a: &Surface,b: &Surface,tol: Tol) -> Option<Option<V>> {
    let (gap,[a,b],p) = least(a,b)?;
    if gap > tol.length() { return Some(None) }
    if gap < -tol.length() { return None }
    touch(a,b,p).is_some_and(|t| alone_over(a,b,&t)).then_some(Some(p))
}

/// **The least distance between two surfaces, in closed form where it has one**: the distance,
/// less than nothing where they cross by so much, the two in the order it is read (`[a, b]`), and
/// the point of `a` it is reached at. Two cylinders whose axes lean apart: the axes' gap less both
/// radii, at the foot of their common normal on the lesser — each bounds a convex rod, and the
/// plane square to that normal between them keeps one on each side. A sphere and a surface whose
/// signed distance (`Surface::implicit`) is the distance itself — a plane, a cylinder, a sphere,
/// a torus — that distance from the centre, unsigned, less the radius, at its foot on the surface:
/// a signed distance changes by no more than the distance moved and is nothing on the surface, so
/// no point of the surface is nearer the centre than it says. A plane and a torus: the core
/// circle's least height over the plane less the tube's radius, below its lowest point — none
/// where the core circle crosses the plane. `None` for any other pair. (A ball reaching past the
/// surface is less than nothing apart by how far it reaches, whether or not the surface crosses its
/// sphere: a torus inside a ball may lie wholly within it, and is read on.)
fn least<'s>(a: &'s Surface,b: &'s Surface) -> Option<(f64,[&'s Surface;2],V)> {
    match (a,b) {
        (Surface::Cylinder(f,r),Surface::Cylinder(g,s)) => {
            let ((x,f,r),(y,g,s)) = if r.abs() <= s.abs() { ((a,f,r.abs()),(b,g,s.abs())) }
                else { ((b,g,s.abs()),(a,f,r.abs())) };
            let (za,zb) = (unit(f.z),unit(g.z));
            let n = cross(za,zb);
            if !(norm(n) > part::PARALLEL) { return None }
            let n = unit(n);
            let apart = dot(sub(g.o,f.o),n);
            // the foot of the common normal on the first's axis, and its point toward the other
            let foot = add(f.o,scale(za,axes_feet(f,g)[0]));
            Some((apart.abs()-r-s,[x,y],add(foot,scale(n,r*apart.signum()))))
        }
        (Surface::Sphere(c,r),x @ (Surface::Plane(_) | Surface::Cylinder(..) | Surface::Sphere(..)
            | Surface::Torus(..)))
            | (x @ (Surface::Plane(_) | Surface::Cylinder(..) | Surface::Torus(..)),Surface::Sphere(c,r)) => {
            let ball = if std::ptr::eq(x,a) { b } else { a };
            let d = x.implicit(c.o);
            Some((d.abs()-r.abs(),[x,ball],sub(c.o,scale(unit(x.gradient(c.o)),d))))
        }
        (Surface::Plane(pl),Surface::Torus(t,big,small))
            | (Surface::Torus(t,big,small),Surface::Plane(pl)) => {
            let plane = if matches!(a,Surface::Plane(_)) { a } else { b };
            let torus = if std::ptr::eq(plane,a) { b } else { a };
            let n = unit(pl.z);
            let z = unit(t.z);
            let level = dot(n,sub(t.o,pl.o));
            let across = sub(n,scale(z,dot(n,z)));
            let reach = big.abs()*norm(across);
            if !(level.abs() > reach) { return None }
            // the core circle's point nearest the plane, and the plane's point under it
            let low = if norm(across) > 0. { sub(t.o,scale(unit(across),big.abs()*level.signum())) }
                else { t.o };
            let under = sub(low,scale(n,dot(n,sub(low,pl.o))));
            Some((level.abs()-reach-small.abs(),[plane,torus],under))
        }
        _ => None,
    }
}

/// **Where two cylinders whose axes lean apart meet, in closed form** (#994, fixture 146): the
/// curve is a graph over the angle `u` round the one of lesser radius, `r`. Its point at `u`,
/// `p = o + r (cos u x + sin u y) + h z` (its frame `o, x, y, z`), is on the other, of radius `s`
/// about the line through `q` along `w`, where `|c + h z|² − ((c + h z) · w)² = s²`, `c = p − h z − q`:
/// a quadratic `A h² + 2 B h + C = 0`, `A = 1 − (z · w)²` (the lean's sine squared), whose roots
/// `h± = (−B ± √D) / A`, `D = B² − A C`, are the two branches. Where `D` keeps above nothing all
/// round, the lesser goes right through the other: two loops, `h+` and `h−`, each a whole turn.
/// Where it falls below, each stretch of `u` between its roots is one loop, `h+` out and `h−`
/// back, joined where `D` is nothing (where the curve turns back in `u`).
///
/// **Three bands** for axes crossing, or passing a hair apart, at radii equal or nearly (the
/// Steinmetz case and those beside it). The two loops then come within `2 √(2 r δ)` of each other
/// at two necks, `δ` the radii's difference, where the surfaces stand `δ` apart:
/// * `δ` and the axes' gap within the tolerance: the singular case, the meeting the two ellipses
///   crossing at the necks — the first cylinder cut by the planes through the axes' crossing
///   square to `z − w` and `z + w` — exact for one radius and crossing axes, within `δ` of the
///   other surface else. Not wider: a plane through the necks (a pocket's floor through a
///   groove's axis) meets each cylinder in curves that, past the tolerance, miss one another by
///   `δ`, and ellipses meeting at a neck there would join them;
/// * past that, where `D` keeps above nothing (the lesser right through the other), the two loops
///   however near their necks, never the ellipses: each a closed trace (`Traced`) whose points are
///   the graph's — on both surfaces to rounding — sampled densely enough that a chord is no longer
///   than a quarter of the branches' gap at its ends, so that the trace's projection between them
///   (`Traced::at`) lands on its own branch and not on the other loop across a neck, which a
///   march does not keep to (the loops `2.7e-3` apart at a neck for radii of 6 a micron apart);
/// * where `D` falls below nothing — a loop turning back, the lesser cutting into the other's side,
///   or one neck closed by an axes' gap — and at a lean under `SHALLOW`: `None`, the meeting
///   traced (`Ssi::Traced`).
///
/// **The lean's bound is the meeting's, not the closed form's.** The graph's own conditioning
/// is far finer: `h` is read over `A = sin² θ` from `B` and `√D`, each rounded to about
/// `ε (r + s)` away from a neck, and a point off by `δh` along the lesser's axis stands `δh sin θ`
/// off the other, so the graph keeps within the tolerance of both down to `sin θ` of about
/// `ε (r + s) / tol`. What a lean
/// under `SHALLOW` bounds is the angle the two meet at along their loops: where the lesser's
/// normal lies along the plane of both axes, it is the lean itself for axes crossing (there
/// `n_a · n_b = ± cos θ`), so somewhere along the meeting a point within `tol` of both is
/// `tol / sin θ` off it — the ill-conditioning `SHALLOW` bounds every meeting by, a trace's
/// included, and a curve given exactly does not take away. The same bound, then, for the same
/// reason: the meeting is left to the trace, which refuses it where it marches that shallow
/// ("nearly touching").
///
/// **But not of one radius with axes that cross** (#931): what is ill placed there is a point known
/// only to be near both, and the ellipses' planes are known by the axes alone, each square to the
/// other, whatever the lean. Off by `e`, in radius or between the axes, the meeting moves by `e /
/// sin θ` along the two; held to the tolerance, `e` is within the tolerance times the lean, which
/// two axes crossing to rounding are at any lean the two are not one surface at.
fn crossed_cylinders(a: &Surface,b: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let (&Surface::Cylinder(f,r),&Surface::Cylinder(g,s)) = (a,b) else { return None };
    let (za,zb) = (unit(f.z),unit(g.z));
    let lean = cross(za,zb);
    let sine = norm(lean);
    if !(sine > part::PARALLEL) { return None }
    let (r,s) = (r.abs(),s.abs());
    // the axes' nearest points, their gap and its middle
    let [t1,t2] = axes_feet(&f,&g);
    let (p1,p2) = (add(f.o,scale(za,t1)),add(g.o,scale(zb,t2)));
    let within = if sine >= SHALLOW { tol.length() } else { tol.length()*sine };
    if (r-s).abs() <= within && distance(p1,p2) <= within {
        let o = scale(add(p1,p2),0.5);
        let mut out = Vec::new();
        for m in [sub(za,zb),add(za,zb)] {
            let m = unit(m);
            out.extend(plane_cylinder(m,dot(m,o),&f,r,tol));
        }
        return Some(out)
    }
    if sine < SHALLOW { return None }
    // the graph over the lesser
    if r <= s { cylinder_loops(a,b,tol) } else { cylinder_loops(b,a,tol) }
}

/// The feet of the common normal of two cylinders' axes (frames `f` and `g`, leaning apart): how
/// far along each axis, from its frame's origin, it stands. Read by the axes' cross product, whose
/// square is the lean's: `1 - cos²`, a difference of ones, kept ten digits fewer than the lean has at
/// a tenth of a degree, and axes that cross were read a nanometre apart.
fn axes_feet(f: &Frame,g: &Frame) -> [f64;2] {
    let (za,zb) = (unit(f.z),unit(g.z));
    let (w,n) = (sub(g.o,f.o),cross(za,zb));
    let den = dot(n,n);
    [dot(cross(w,zb),n)/den,dot(cross(w,za),n)/den]
}

/// `crossed_cylinders`' loops: the graph of the meeting of cylinder `a` (frame `f`, radius `r`) with
/// cylinder `b` (frame `g`, radius `s`) over the angle round `a`, the lesser, as closed traces.
fn cylinder_loops(a: &Surface,b: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    use std::f64::consts::TAU;
    let (&Surface::Cylinder(f,r),&Surface::Cylinder(g,s)) = (a,b) else { return None };
    let (r,s) = (r.abs(),s.abs());
    let (z,wz) = (unit(f.z),unit(g.z));
    let aa = 1.-dot(z,wz)*dot(z,wz);
    let rim = |u: f64| { let (sn,cs) = u.dsin_cos(); add(f.o,add(scale(f.x,r*cs),scale(f.y,r*sn))) };
    // B and D at u, the discriminant read as one product less another
    let bd = |u: f64| {
        let c = sub(rim(u),g.o);
        let (cw,cz) = (dot(c,wz),dot(c,z));
        let bb = cz-cw*dot(z,wz);
        let cc = dot(c,c)-cw*cw-s*s;
        (bb,bb*bb-aa*cc)
    };
    // the branch's point at u, and the gap between the branches there
    let at = |u: f64,side: f64| -> (f64,V,f64) {
        let (bb,dd) = bd(u);
        (u,add(rim(u),scale(z,(-bb+side*dd.max(0.).sqrt())/aa)),2.*dd.max(0.).sqrt()/aa)
    };
    // **Whether D keeps one sign all round**, which is all the graph asks of it: its roots
    // isolated from enclosures of it (`util::isolate`), so no dip below nothing is missed for
    // falling between samples, however narrow (a neck where the axes pass a hair apart is
    // `√(2 e / r)` wide), and a dip to within D's rounding of nothing is a touch, not read
    // either way
    use crate::util::isolate::{any_root,Formula,Written};
    let d = Discriminant {k:sub(f.o,g.o),x:f.x,y:f.y,z,w:wz,r,s,aa};
    let near = |u: f64| d.jet(Jet::at(Iv::point(u))).v.has_zero();
    // (only whether there is a root is read: a loop that turns back is traced)
    let Ok(turns) = any_root(&Written(d),[0.,TAU],0.,&near) else { return None };
    // one branch from `u0` to `u1`, its points, refined while a chord stands longer than a quarter
    // of the branches' gap at its ends (so a projection between them keeps to its own loop across
    // a neck) or than `LOOP_CHORD` of the radius — down to a chord within the arrangement's reach
    // of its ends (`2 ON_CURVE tol`: each of its points within `ON_CURVE tol` of one of them), or
    // one whose middle the parameter no longer parts from its ends; `None` past `LOOP_POINTS`
    // points, the meeting traced
    let (longest,shortest) = (LOOP_CHORD*r,2.*tol.on_curve());
    // (each point read once, carried with its parameter and gap by the intervals it bounds)
    let branch = |u0: f64,u1: f64,side: f64| -> Option<Vec<V>> {
        let n = (((u1-u0)/TAU*64.).ceil() as usize).max(8);
        let mut done: Vec<V> = Vec::new();
        let ends: Vec<(f64,V,f64)> = (0..=n).map(|j| at(u0+(u1-u0)*j as f64/n as f64,side)).collect();
        let mut stack: Vec<[(f64,V,f64);2]> = (0..n).rev().map(|j| [ends[j],ends[j+1]]).collect();
        while let Some([(x,p,gx),(y,q,gy)]) = stack.pop() {
            let chord = distance(p,q);
            let bar = longest.min(0.25*gx.min(gy).max(0.));
            let mid = 0.5*(x+y);
            if chord > bar && chord > shortest && mid != x && mid != y {
                if done.len()+stack.len() >= LOOP_POINTS { return None }
                let m = at(mid,side);
                stack.push([m,(y,q,gy)]);
                stack.push([(x,p,gx),m]);
                continue
            }
            if done.is_empty() { done.push(p) }
            done.push(q);
        }
        Some(done)
    };
    let traced = |pts: Vec<V>| Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(a.clone(),b.clone(),pts,true)));
    if !turns {
        if bd(0.).1 < 0. { return Some(Vec::new()) }
        // right through: two loops, each a whole turn
        let mut out = Vec::new();
        for side in [1.,-1.] {
            let mut pts = branch(0.,TAU,side)?;
            pts.pop();
            let first = pts[0];
            pts.push(first);
            out.push(traced(pts));
        }
        return Some(out)
    }
    // a loop that turns back where D is nothing (the lesser cutting into the other's side, or a
    // neck the axes' gap closes): traced (`Ssi::Traced`)
    None
}

/// **A loop's chord, as a share of the lesser radius**: no chord of `crossed_cylinders`' traces is
/// longer than an eighth of the radius it is a graph round, so it sags no more than `r / 512`
/// where the loop bends as the cylinder does (`c² / 8 r`), and the parabola `Traced::guess` reads
/// between its points starts `Traced::project` well inside the one point of both surfaces it
/// settles at.
const LOOP_CHORD: f64 = 1./8.;

/// **The most points a loop of `crossed_cylinders` is refined to**: a guard on the work, not a
/// reading — past it the loop is not given in closed form, and the meeting is traced.
const LOOP_POINTS: usize = 200_000;

/// `cylinder_loops`' discriminant `D(u) = B² − A C` round the lesser cylinder (`u` its angle),
/// as one formula over `Num`, so its roots are isolated from its own enclosures
/// (`util::isolate`).
#[derive(Clone,Copy)]
struct Discriminant { k: V,x: V,y: V,z: V,w: V,r: f64,s: f64,aa: f64 }

impl crate::util::isolate::Formula for Discriminant {
    fn jet<T: crate::util::interval::Num>(&self,u: Jet<T>) -> Jet<T> {
        let (sn,cs) = u.sin_cos();
        // `c = rim(u) − g.o`, by its components
        let c: [Jet<T>;3] = std::array::from_fn(|i|
            Jet::of(self.k[i])+cs.times(self.r*self.x[i])+sn.times(self.r*self.y[i]));
        let along = |v: V| c[0].times(v[0])+c[1].times(v[1])+c[2].times(v[2]);
        let (cw,cz) = (along(self.w),along(self.z));
        let bb = cz-cw.times(dot(self.z,self.w));
        let cc = c[0]*c[0]+c[1]*c[1]+c[2]*c[2]-cw*cw-Jet::of(self.s*self.s);
        bb*bb-cc.times(self.aa)
    }
}

/// **The line two cylinders or cones with parallel axes touch along**, where they do: at two
/// heights the circles they cut from a plane square to the axes touch, within `tol` (the distance
/// between their centres the sum or the difference of their radii), and the line through the two
/// points they touch at lies on both. None where they do not touch so at both heights, or a radius
/// there is none (past an apex).
fn parallel_touch(a: &Surface,b: &Surface,tol: Tol) -> Option<Curve> {
    let (f,g) = (*a.frame(),*b.frame());
    let z = unit(f.z);
    let sense = dot(g.z,z).signum();
    let scale_of = radius_at(a,0.)?.max(radius_at(b,dot(sub(f.o,g.o),z)*sense)?).max(1.);
    let touch = |h: f64| -> Option<V> {
        let c1 = add(f.o,scale(z,h));
        let hg = dot(sub(c1,g.o),z)*sense;
        let c2 = add(g.o,scale(g.z,hg));
        let (r1,r2) = (radius_at(a,h)?,radius_at(b,hg)?);
        if !(r1 > tol.length() && r2 > tol.length()) { return None }
        let w = sub(sub(c2,c1),scale(z,dot(sub(c2,c1),z)));
        let d = norm(w);
        if d <= tol.length() { return None }
        let w = scale(w,1./d);
        // externally (the far circle beside it), or the one within the other
        if (d-(r1+r2)).abs() <= tol.length() { Some(add(c1,scale(w,r1))) }
        else if (d-(r1-r2).abs()).abs() <= tol.length() { Some(add(c1,scale(w,if r1 >= r2 { r1 } else { -r1 }))) }
        else { None }
    };
    let (h0,h1) = [(0.,scale_of),(0.,-scale_of)].into_iter().find(|&(h0,h1)| touch(h0).is_some() && touch(h1).is_some())?;
    let (p,q) = (touch(h0)?,touch(h1)?);
    Some(Curve::Line {p,d:unit(sub(q,p))})
}

/// Whether two lines' sheets are screwed by one screw: their axes along one another and through
/// one another within `tol`, and the same pitch.
fn one_screw(l: &super::blend::ScrewedLine,m: &super::blend::ScrewedLine,tol: Tol) -> bool {
    let off = sub(m.centre,l.centre);
    norm(cross(l.axis,m.axis)) <= part::PARALLEL && norm(sub(off,scale(l.axis,dot(off,l.axis)))) <= tol.length()
        && (l.pitch()-m.pitch()).abs() <= part::ROUNDED*l.pitch().abs().max(m.pitch().abs())
}

/// **The helix two sheets of one screw meet in, as `u` on the first** (`on`): its line meets the
/// second's carried to its height, both square to the axis — `Some(None)` where the two lines run
/// parallel there and apart, so the sheets meet nowhere. `None` where they are not two such sheets,
/// or are one.
pub(crate) fn helix_between(on: &super::blend::Blend,by: &super::blend::Blend,tol: Tol) -> Option<Option<f64>> {
    let (l,m) = (by.screwed_line()?,on.screwed_line()?);
    if !one_screw(&l,&m,tol) || !l.level() || !m.level() { return None }
    // `by`'s line screwed to `on`'s height, and where the two meet in that level
    let turn = dot(sub(m.p0,l.p0),l.axis)/l.pitch();
    let screwed = super::geom::Carry::Screw {center:l.centre,axis:l.axis,angle:turn,advance:l.pitch()*turn};
    let (p,d) = (screwed.at(l.p0,1.),screwed.dir(l.run,1.));
    let cr = cross(d,m.run);
    if norm(cr) <= part::ROUNDED*norm(d)*norm(m.run) {
        // parallel: apart, or one line (one sheet)
        let gap = sub(m.p0,p);
        return (norm(sub(gap,scale(d,dot(gap,d)/dot(d,d)))) > tol.length()).then_some(None)
    }
    // p0 + t run on the line through p along d: (p0 − p + t run) × d = 0
    Some(Some(dot(cross(sub(m.p0,p),d),cr)/dot(cr,cr)))
}

/// **Two sheets lines screw into by one screw meet in helices** (#777 M5: a leaning edge's patch and
/// its neighbour's sheet, which share the helix of their common corner): a point of `on`'s line,
/// `p(u) = p₀ + u Δ`, lies on `by`'s sheet where the screw carries some point of `by`'s line onto it,
/// `p(u) = screw_θ(q(w))` — three equations in `(u, w, θ)`, `θ` over the turns the two sheets' spans
/// differ by, isolated by the Krawczyk operator over the system's own Jacobian enclosed in intervals
/// (`util::isolate::solve`, #777 M1, #814). Each root's
/// meeting is the helix of `p(u)`, `on`'s rail there (`blend::Iso`), exact where a trace would fit it
/// — and a fit's end, leaning a few degrees off, once ordered the curves leaving a corner wrongly.
/// `None` for sheets of different screws, or where the search gives up.
fn screwed_lines_meeting(on: &std::sync::Arc<super::blend::Blend>,by: &super::blend::Blend,tol: Tol) -> Option<Vec<Curve>> {
    let (m,l) = (on.screwed_line()?,by.screwed_line()?);
    if !one_screw(&l,&m,tol) { return None }
    let (c,k) = (l.centre,l.axis);
    // the turn `θ` that carries `by`'s line onto a point of `on`'s: `by`'s span less `on`'s
    let (a0,a1) = (m.angle.min(0.),m.angle.max(0.));
    let (b0,b1) = (l.angle.min(0.),l.angle.max(0.));
    let span = [b0-a1,b1-a0];
    // the screw a radian of turn at a time, `θ` its parameter
    let screw = Carry::Screw {center:c,axis:k,angle:1.,advance:l.pitch()};
    let f = |x: [f64;3]| -> ([f64;3],[[f64;3];3]) {
        let (u,w,t) = (x[0],x[1],x[2]);
        let p = add(m.p0,scale(m.run,u));
        let sq = screw.at(add(l.p0,scale(l.run,w)),t);
        let (rq,dt) = (screw.dir(l.run,t),screw.rate(sq));
        (std::array::from_fn(|i| p[i]-sq[i]),std::array::from_fn(|i| [m.run[i],-rq[i],-dt[i]]))
    };
    let reach = norm(sub(l.p0,c))+norm(l.run);
    // `F` and its Jacobian `[Δ_on, −R(θ) Δ_by, −rate]` in intervals
    use crate::enclose::{add3,c3,scale3,sub3,Carried};
    let over = |b: &[[f64;2];3]| -> ([Iv;3],[[Iv;3];3]) {
        let [u,w,t] = b.map(|s| Iv::new(s[0],s[1]));
        let screwed = Carried::new(&screw,t);
        let p = add3(c3(m.p0),scale3(c3(m.run),u));
        let sq = screwed.at(add3(c3(l.p0),scale3(c3(l.run),w)));
        let (rq,dt) = (screwed.dir(c3(l.run)),screwed.rate(sq));
        (sub3(p,sq),std::array::from_fn(|i| [Iv::point(m.run[i]),-rq[i],-dt[i]]))
    };
    let sys = crate::util::isolate::Closures {at:&f,over:&over};
    let size = norm(m.run).max(norm(l.run)).max(reach);
    let width = tol.bracket()/size.max(part::NOUGHT);
    let near = |x: [f64;3]| { let (v,_) = f(x); norm(v) <= tol.length() };
    let found = crate::util::isolate::solve::<3>(&sys,[[0.,1.],[0.,1.],span],width,&near).ok()?;
    let mut us: Vec<f64> = found.into_iter().map(|r| r.at[0].clamp(0.,1.)).collect();
    us.sort_by(f64::total_cmp);
    us.dedup_by(|y,x| (*y-*x).abs()*norm(m.run) <= tol.length());
    Some(us.into_iter().map(|u| crate::blend::Iso::curve(on.clone(),u)).collect())
}

/// `|w₀ + m u − (c₀ cos s(u) + (k × c₀) sin s(u))|² − r²`, `s(u) = s₀ + s₁ u` (`screwed_line_circle`),
/// written once over `Num`.
struct LineRound { w0: V,m: V,c0: V,kc0: V,turn: [f64;2],r: f64 }

impl crate::util::isolate::Formula for LineRound {
    fn jet<T: crate::util::interval::Num>(&self,u: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        let (sn,cs) = (u.times(self.turn[1])+Jet::of(self.turn[0])).sin_cos();
        let e: [Jet<T>;3] = std::array::from_fn(|i| Jet::of(self.w0[i])+u.times(self.m[i])-cs.times(self.c0[i])-sn.times(self.kc0[i]));
        e[0]*e[0]+e[1]*e[1]+e[2]*e[2]-Jet::of(self.r*self.r)
    }
}

/// **A sheet a line screws into meets a sheet a level circle screws into by the same screw in
/// helices** (#780 C2: a cone's contact ruling under a screw, screwed into a patch, against its own
/// rim's sheet, which share the helix of the ruling's end on the rim): the screw keeps each sheet,
/// so the line's point `p(u)` is on the circle's where the screw carries it to the circle's height
/// onto the circle — `g(u) = |w(u) − R_{s(u)} c₀|² − r²`, `w(u)` the point's offset from the axis,
/// `c₀` the circle's centre's, `s(u)` the turn its climb to the circle's height takes, linear in
/// `u` — and where the helix of `p(u)` over the line's sheet reaches heights the circle's sheet
/// holds. Written once over `Num` and isolated by its enclosures (`util::isolate`, #814), each root's meeting the
/// line's sheet's rail there (`blend::Iso`). `None` where the two are not such sheets of one screw,
/// or where the search gives up.
fn screwed_line_circle(on: &std::sync::Arc<super::blend::Blend>,by: &super::blend::Blend,tol: Tol) -> Option<Vec<Curve>> {
    let (l,c) = (on.screwed_line()?,by.level_circle()?);
    let k = c.axis;
    let perp = |x: V| sub(x,scale(k,dot(x,k)));
    if l.angle == 0. || c.angle == 0. { return None }
    let pitch = c.rise/c.angle;
    if norm(cross(l.axis,k)) > part::PARALLEL || norm(perp(sub(l.centre,c.centre))) > tol.length()
        || (l.pitch()-pitch).abs() > part::ROUNDED*pitch.abs().max(part::NOUGHT) { return None }
    let (w0,m) = (perp(sub(l.p0,c.centre)),perp(l.run));
    let c0 = perp(sub(c.frame.o,c.centre));
    // the line's point's height over the circle's
    let z = |u: f64| dot(sub(add(l.p0,scale(l.run,u)),c.frame.o),k);
    // the turn that takes the circle's sheet up to the line's point's height, and its rate
    let (s0,s1) = (z(0.)/pitch,dot(l.run,k)/pitch);
    let formula = crate::util::isolate::Written(LineRound {w0,m,c0,kc0:cross(k,c0),turn:[s0,s1],r:c.r});
    let g = |u: f64| { use crate::util::isolate::Function; formula.at(u).0 };
    let size = (norm(w0)+norm(m)+norm(c0)).max(c.r).max(part::NOUGHT);
    let roots = crate::util::isolate::roots(&formula,[0.,1.],tol.root()/size,&|u| g(u).abs() <= 2.*c.r*tol.length()).ok()?;
    // the circle's sheet's `v` at the line's point at `u` carried `t` along the line's sheet
    let v_at = |u: f64,t: f64| (z(u)+l.rise*dot(l.axis,k)*t)/c.rise;
    let slack = part::PARAM_SLACK;
    Some(roots.into_iter().map(|r| r.at).filter(|&u| {
        let (a,b) = (v_at(u,0.),v_at(u,1.));
        a.min(b) <= 1.+slack && a.max(b) >= -slack
    }).map(|u| crate::blend::Iso::curve(on.clone(),u)).collect())
}

/// **Where a sheet a line screws into meets a surface it shares the screw's axis with**, in closed
/// form (`Blend::screwed_line`): the screw keeps the cylinder about its axis and the other sheet of
/// one screw, so they meet where the line does, carried — helices, each the sheet's rail at the
/// line's point there (`blend::Iso`). A coaxial cylinder of radius `r` meets the line where
/// `|ρ(u)| = r`, two points, or one where the line passes the axis at `r` within `tol` (the sheet
/// tangent to the cylinder along that point's helix, judged by the gap); another sheet of the same
/// pitch, at the point where its level line meets this one's line carried to its height
/// (`helix_between`). A plane square to the axis meets a level line's sheet in one ruling, the line
/// carried to its height, where that lies on the sheet; any other plane in its cut
/// (`blend::SheetCut`) and the rulings it holds. Anything else: `None`, traced.
fn screwed_meeting(a: &Surface,b: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let (blend,other,sheet) = match a.defined_shared::<super::blend::Blend>() {
        Some(x) => (x,b,a),
        None => (b.defined_shared::<super::blend::Blend>()?,a,b),
    };
    let blend = &blend;
    if let Some(curves) = screwed_circle_meeting(sheet,blend,other,tol) { return Some(curves) }
    if let Surface::Sphere(sp,r) = other { if let Some(circle) = pipe_end(blend,sp.o,r.abs(),tol) {
        return Some(vec![circle]) } }
    if let Surface::Cylinder(cy,r) = other { if let Some(curves) = screwed_circle_round(blend,cy,r.abs(),tol) { return Some(curves) } }
    if let Surface::Plane(pl) = other {
        if let Some(curves) = screwed_circle_level(sheet,blend,pl,tol).or_else(|| pipe_plane(sheet,blend,pl,tol)) { return Some(curves) }
    }
    if let Some(ob) = other.defined_shared::<super::blend::Blend>() {
        let ob = &ob;
        if let Some(curves) = pipes_meeting(blend,ob,tol).or_else(|| screwed_line_circle(blend,ob,tol)).or_else(|| screwed_line_circle(ob,blend,tol)) {
            return Some(curves)
        }
    }
    let line = blend.screwed_line()?;
    let (o,z,a0,run) = (line.centre,line.axis,line.p0,line.run);
    let perp = |x: V| sub(x,scale(z,dot(x,z)));
    let iso = |u: f64| crate::blend::Iso::curve(blend.clone(),u);
    let ruling = |v: f64| Curve::Line {p:blend.carry.at(a0,v),d:unit(blend.carry.dir(run,v))};
    match other {
        Surface::Cylinder(c,r) if norm(cross(c.z,z)) <= part::PARALLEL && norm(perp(sub(c.o,o))) <= tol.length() =>
            Some(line.helices_at(*r,tol.length())?.into_iter().map(iso).collect()),
        Surface::Plane(f) if norm(cross(f.z,z)) <= part::PARALLEL && line.level() => {
            // the ruling at the plane's height: `v` where the line climbs to it
            let v = line.v_at(f.o);
            let slack = tol.length()/line.rise.abs();
            if !(-slack..=1.+slack).contains(&v) { return Some(vec![]) }
            Some(vec![ruling(v)])
        }
        Surface::Plane(f) => {
            // the rulings running parallel to the plane: `β(v) = n·R(θ v) Δ` none, `P cos θ + Q sin θ
            // + R₀ = 0`; held where the ruling stands within `tol` of the plane
            let (n,h,angle) = (f.z,dot(f.z,f.o),line.angle);
            let (p,q,r0) = (dot(n,perp(run)),dot(n,cross(z,run)),dot(n,z)*dot(z,run));
            let amplitude = p.dhypot(q);
            let mut held = Vec::new();
            if amplitude > part::ROUNDED*norm(run) && r0.abs() <= amplitude {
                let (phi,w) = (q.datan2(p),(-r0/amplitude).clamp(-1.,1.).dacos());
                for base in [phi+w,phi-w] {
                    // every turn of the root the sheet's stretch holds, a margin past it
                    let first = ((angle.min(0.)-TURN_MARGIN*angle.abs()-base)/std::f64::consts::TAU).floor() as i64;
                    let last = ((angle.max(0.)+TURN_MARGIN*angle.abs()-base)/std::f64::consts::TAU).ceil() as i64;
                    for m in first..=last {
                        let v = (base+std::f64::consts::TAU*m as f64)/angle;
                        if !(-TURN_MARGIN..=1.+TURN_MARGIN).contains(&v) { continue }
                        // the ruling's reach to the plane, `α`
                        if (dot(n,blend.carry.at(a0,v))-h).abs() <= tol.length() && !held.iter().any(|&x: &f64| (x-v).abs() <= part::PARALLEL) { held.push(v) }
                    }
                }
            }
            held.sort_by(f64::total_cmp);
            let mut out: Vec<Curve> = held.iter().map(|&v| ruling(v)).collect();
            out.push(super::blend::SheetCut::new(blend.clone(),n,h,held)?.curve());
            Some(out)
        }
        Surface::Cone(..) => screwed_line_cone(sheet,blend,&line,other,tol),
        Surface::Defined(_,ref d) if let Some(ob) = d.shared::<super::blend::Blend>() => match helix_between(&ob,blend,tol) {
            Some(h) => Some(h.map(|u| crate::blend::Iso::curve(ob.clone(),u)).into_iter().collect()),
            None => screwed_lines_meeting(&ob,blend,tol),
        },
        _ => None,
    }
}

/// **A plane's meeting with a wall whose run is a line, in closed form**: a flat face's family wall
/// (#880 T1d, `swept::general`), its rulings the face's characteristic chords, `S(u, s) = A(s) +
/// u (B(s) − A(s))`. The chord at `s` crosses the plane `n·x = h` at `u = α/(α − γ)`, `α = n·A − h`
/// and `γ = n·B − h`, wherever the two differ in sign: the meeting is `C(s) = A + u (B − A)` over
/// each stretch of the interval where they do, ended where a rail crosses the plane (`α` or `γ`
/// nought, its root found by halving) or at the interval's end. `C` runs as smoothly in `s` as the
/// wall does, through the cusp it has in space where the plane crosses the wall's fold — the rail
/// there the wall's edge of regression, the chords tangent to it, `C′` nought: marched along
/// `∇a × ∇b`, the turn grew without bound toward it, the march stopped short of it and the fit by
/// chord length strayed off the surfaces (the helical rack of 14 teeth, its reach's end plane
/// across the flank's wall beside the undercut). Each stretch is the cubic interpolating `C` at
/// parameters `s`, samples halved until it stands within a quarter of `tol` of `C` between them.
/// `None`, traced, for any other wall, a ring's, where a rail touches the plane without crossing
/// it, or the plane holds a chord.
fn wall_plane(w: &super::family::Sheet,n: V,h: f64,tol: Tol) -> Option<Vec<Curve>> {
    use super::family::Run;
    if !matches!(w.run,Run::Line) || w.is_ring() || w.closed { return None }
    let [a,b] = w.span();
    if !(b > a) { return None }
    let ends = |s: f64| { let k = w.numbers(s); (super::family::v3(&k,0),super::family::v3(&k,3)) };
    let reach = |s: f64| { let (p,q) = ends(s); (dot(n,p)-h,dot(n,q)-h) };
    let size = w.size().max(tol.length());
    // the interval sampled piece by piece, its joints among the samples
    let mut ss: Vec<f64> = Vec::new();
    for sp in &w.stations.spans {
        for k in 0..32 { ss.push(sp[0]+(sp[1]-sp[0])*k as f64/32.) }
    }
    ss.push(b);
    ss.dedup_by(|x,y| (*x-*y).abs() <= part::SETTLED*(b-a));
    let at: Vec<(f64,f64)> = ss.iter().map(|&s| reach(s)).collect();
    // (refused where a rail comes to the plane without crossing it, or the plane holds a chord:
    // a stretch pinched to a point, or a chord with no one crossing)
    let near = part::FINE*size;
    for k in 0..at.len() {
        let (x,y) = at[k];
        if x.abs() <= near && y.abs() <= near { return None }
        if k > 0 && k+1 < at.len() {
            for f in [|p: (f64,f64)| p.0,|p: (f64,f64)| p.1] {
                let (l,m,r) = (f(at[k-1]),f(at[k]),f(at[k+1]));
                if m.abs() <= near && l.signum() == r.signum() && l.abs() > m.abs() && r.abs() > m.abs() { return None }
            }
        }
    }
    // where `f` changes sign between `s0` and `s1`, halved to the rounding
    let root = |f: &dyn Fn(f64) -> f64,mut lo: f64,mut hi: f64| {
        let flo = f(lo);
        for _ in 0..200 {
            let m = 0.5*(lo+hi);
            if !(m > lo && m < hi) { break }
            if (f(m) > 0.) == (flo > 0.) { lo = m } else { hi = m }
        }
        0.5*(lo+hi)
    };
    let crosses = |(x,y): (f64,f64)| (x > 0.) != (y > 0.);
    // the stretches, each from where the chord comes to cross the plane to where it stops
    let mut stretches: Vec<[f64;2]> = Vec::new();
    let mut open: Option<f64> = crosses(at[0]).then_some(a);
    for k in 1..at.len() {
        let (s0,s1) = (ss[k-1],ss[k]);
        let (was,is) = (crosses(at[k-1]),crosses(at[k]));
        if was == is {
            // (both ends of the chord crossing the plane together within a sample step: a stretch
            // too short to sample, refused)
            if (at[k-1].0 > 0.) != (at[k].0 > 0.) && (at[k-1].1 > 0.) != (at[k].1 > 0.) { return None }
            continue
        }
        // the rail whose reach changed sign there
        let s = if (at[k-1].0 > 0.) != (at[k].0 > 0.) { root(&|s| reach(s).0,s0,s1) } else { root(&|s| reach(s).1,s0,s1) };
        if is { open = Some(s) } else if let Some(o) = open.take() { stretches.push([o,s]) }
    }
    if let Some(o) = open { stretches.push([o,b]) }
    let point = |s: f64| { let (p,q) = ends(s); let (x,y) = (dot(n,p)-h,dot(n,q)-h);
        let u = if x == y { 0. } else { (x/(x-y)).clamp(0.,1.) }; add(p,scale(sub(q,p),u)) };
    let mut out = Vec::new();
    for [s0,s1] in stretches {
        if !(s1 > s0) { continue }
        // the samples: the stretch's ends, the wall's joints inside it, and 16 a piece between
        let mut ts: Vec<f64> = vec![s0];
        for sp in &w.stations.spans {
            for k in 0..16 { let s = sp[0]+(sp[1]-sp[0])*k as f64/16.; if s > s0 && s < s1 { ts.push(s) } }
        }
        ts.push(s1);
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x,y| (*x-*y).abs() <= part::ROUNDED*(s1-s0));
        let mut fitted = None;
        for _ in 0..24 {
            if ts.len() > 1 << 15 { return None }
            let pts: Vec<V> = ts.iter().map(|&s| point(s)).collect();
            let spline = super::nurbs::interpolate(&pts,&ts,3.min(ts.len()-1))?;
            // each gap read at its quarters, and halved where the cubic strays from `C`
            let off: Vec<bool> = ts.windows(2).map(|g| (1..4).any(|j| {
                let s = g[0]+(g[1]-g[0])*j as f64/4.;
                distance(spline.point(s),point(s)) > tol.fit()
            })).collect();
            if !off.contains(&true) { fitted = Some(spline); break }
            let mut next = vec![ts[0]];
            for (k,g) in ts.windows(2).enumerate() { if off[k] { next.push(0.5*(g[0]+g[1])) } next.push(g[1]) }
            ts = next;
        }
        out.push(Curve::BSpline(std::sync::Arc::new(fitted?)));
    }
    Some(out)
}

/// **A sheet a line screws into meets a cone in closed form** (#780 C2: a cone's contact ruling
/// under a screw, screwed into a patch, against the cone at an end pose, which holds that ruling
/// and touches the patch all along it). The sheet's ruling at `v`, `S(u, v) = P(v) + u D(v)`, meets
/// the cone `|w|² = (r + h tan α)²` where `A(v) u² + B(v) u + C(v) = 0`: two roots `u±(v)` over the
/// `v` where the discriminant holds (`branches`), run off where a root leaves the sheet's reach. A
/// ruling the cone holds (`A = B = C = 0`, where `C` crosses nought or, touching, turns:
/// `roots::sampled_roots`) is returned whole, and the cut runs into it at its limit there, the roots
/// of the coefficients' first differences across it where the sheet crosses the cone along it, of
/// their second where it touches (read a hair off it, where the coefficients' rounding is still
/// below what they have grown to). The quadratic is the double cone's: a root is kept on the cone's
/// own nappe alone (`r + h tan α ≥ 0`), and within a margin of the sheet's sides (`RULING_MARGIN`).
/// Its points are written in closed form and handed over as traced meetings (`Traced`), so no near
/// touch is traced.
fn screwed_line_cone(sheet: &Surface,blend: &std::sync::Arc<super::blend::Blend>,line: &super::blend::ScrewedLine,other: &Surface,tol: Tol)
    -> Option<Vec<Curve>> {
    use super::geom::Traced;
    let Surface::Cone(f,r0,al) = *other else { return None };
    let (t,z) = (al.dtan(),unit(f.z));
    let (p0,run) = (line.p0,line.run);
    let coefficients = |v: f64| -> [f64;3] {
        let (p,d) = (blend.carry.at(p0,v),blend.carry.dir(run,v));
        let a0 = sub(p,f.o);
        let (h0,h1) = (dot(a0,z),dot(d,z));
        let (w0,w1) = (sub(a0,scale(z,h0)),sub(d,scale(z,h1)));
        let e = r0+t*h0;
        [dot(w1,w1)-t*t*h1*h1,2.*(dot(w0,w1)-t*h1*e),dot(w0,w0)-e*e]
    };
    let size = norm(sub(p0,f.o))+norm(run)+r0.abs();
    let hair = V_HAIR;
    // the rulings the cone holds: the roots of `C` (the ruling's foot on the cone), crossings or
    // touches, and the sheet's own ends, where all three coefficients vanish
    let held: Vec<f64> = {
        const N: usize = 2048;
        let c_of = |v: f64| coefficients(v)[2];
        let ts: Vec<f64> = (0..=N).map(|i| i as f64/N as f64).collect();
        let cs: Vec<f64> = ts.iter().map(|&v| c_of(v)).collect();
        // (a root read within rounding of the squared lengths `C` is: one touching grows as the
        // square of the way from it, and a looser reading would take a stretch of rulings for it)
        let found = crate::util::roots::sampled_roots(c_of,|v| (c_of(v+part::NUDGE)-c_of(v-part::NUDGE))/(2.*part::NUDGE),&ts,&cs,part::PART*size*size,part::PARAM_NOUGHT);
        let mut held: Vec<f64> = Vec::new();
        for v in [0.,1.].into_iter().chain(found.into_iter().map(|r| r.at)) {
            if coefficients(v).iter().all(|x| x.abs() <= 2.*size*tol.length()) && !held.iter().any(|&w| (w-v).abs() <= hair) { held.push(v) }
        }
        held
    };
    // the two roots `u± = (−B ± √D) / 2A`, each by its sign of the root (read without cancellation,
    // `q = −(B + sgn B √D) / 2` and the two `q / A` and `C / q`), so each branch keeps its index
    // through `A = 0`: there one root runs off to infinity and the other passes through finite, and
    // where the ruling runs along the cone's generators at every `v` (a 60° thread's flank under a
    // 120° countersink) `A` is nought but for its rounding — the larger root first, the finite one
    // took index 0 or 1 as that rounding's sign fell, and the meeting, one curve, was cut into some
    // 36,000 pieces, each read against every edge of both solids
    let quadratic = |[a,b,c]: [f64;3]| -> Option<[f64;2]> {
        let disc = b*b-4.*a*c;
        if !(disc >= 0.) { return None }
        let q = -0.5*(b+disc.sqrt().copysign(b));
        if q == 0. { return (a != 0.).then(|| [-b/(2.*a);2]) }
        // (`q / A` is `u−` where `B ≥ 0`, `u+` where not)
        Some(if b.is_sign_negative() { [q/a,c/q] } else { [c/q,q/a] })
    };
    // at a held ruling, approached from `side`, the roots of the first differences across it, or
    // where they stand within rounding of none (the sheet touching the cone along it), the second
    let limit = |w: f64,side: f64| -> Option<[f64;2]> {
        let (q1,q0) = (coefficients(w+hair),coefficients(w-hair));
        let first: [f64;3] = std::array::from_fn(|k| side*(q1[k]-q0[k]));
        let second: [f64;3] = std::array::from_fn(|k| q1[k]+q0[k]);
        let big = |q: &[f64;3]| q.iter().fold(0f64,|m,x| m.max(x.abs()));
        quadratic(if big(&first) > big(&second) { first } else { second })
    };
    // (the meeting run a margin past the sheet's sides and no farther, its ends there found by
    // `branches`: run a whole ruling past either side, two thirds of the trace of a thread's flank
    // under its countersink lay off the sheet, where its points' feet, the sheet's at its side,
    // stood off them, and each was searched for cold)
    let reach = |u: f64| (-RULING_MARGIN..=1.+RULING_MARGIN).contains(&u);
    // (and on the cone's own nappe: the quadratic is the double cone's, `e²`, and a root where `e`
    // is negative is a meeting with its mirror through the apex — a thread's other flank, a turn
    // below a countersink, traced 3.1 off the cone it was handed over as meeting, and each of its
    // points' projections onto the two ran off sixty units)
    let nappe = |x: V| r0+t*dot(sub(x,f.o),z) >= -tol.length();
    let point = |u: f64,v: f64| reach(u).then(|| add(blend.carry.at(p0,v),scale(blend.carry.dir(run,v),u))).filter(|&x| nappe(x));
    // (no chord longer than a step of the cone's circle where the chord stands: a long sheet's even
    // samples, a turn of a line screwed across the box, once stood chords a twentieth of its radius
    // apart. The circle's radius there, not at the cone's frame: a cone framed at its apex, a
    // countersink revolved from a triangle, has none there, and its meeting with a thread's flank,
    // stepped as if its every circle were the least, was cut into 2.4 million chords)
    let radius = |p: V| super::geom::off_axis(p,f.o,z);
    let apart = |x: f64,y: f64,v: f64,w: f64| match (point(x,v),point(y,w)) {
        (Some(p),Some(q)) => distance(p,q) > std::f64::consts::PI/1024.*radius(p).max(radius(q)).max(CHORD_LEAST*size),
        _ => false,
    };
    // (a held ruling the sheet holds on the mirror alone is none of the cone's: `e` is linear along
    // it, so it reaches the cone's own nappe within the sheet only if an end of it does)
    let mut out: Vec<Curve> = held.iter().filter(|&&v| point(0.,v).is_some() || point(1.,v).is_some())
        .map(|&v| Curve::Line {p:blend.carry.at(p0,v),d:unit(blend.carry.dir(run,v))}).collect();
    let roots = |v: f64| quadratic(coefficients(v));
    out.extend(branches(&Branches {roots:&roots,real:&|v| roots(v).is_some(),point:&point,apart:&apart,coincide:&held,limit:&limit,hair},
        &|pts,closed| Curve::Traced(std::sync::Arc::new(Traced::new(sheet.clone(),other.clone(),pts,closed)))));
    Some(out)
}

/// **A level circle screwed**, read off a blend (`Blend::level_circle`): the screw's centre, unit
/// axis, turn and rise over the blend's `v`, and the circle (its frame, square to the axis, and
/// radius).
fn screwed_circle(blend: &super::blend::Blend) -> Option<(V,V,f64,f64,Frame,f64)> {
    blend.level_circle().map(|c| (c.centre,c.axis,c.angle,c.rise,c.frame,c.r))
}

/// **Two circles screwed by one screw, as one surface**: the second's circle, screwed to the
/// first's height, is the first's — a sheet a rim screws into, carried on along the screw, holds the
/// other rim of a tool as tall as a whole number of leads (#721 F2c5), and a ball's pipe entered
/// stretch by stretch is one surface over its stretches (#780 L1). One surface only where the two
/// sheets share some of the screw's turn (`screwed_overlap`); apart, they are two stretches of one
/// sheet.
fn one_screwed_circle(a: &super::blend::Blend,b: &super::blend::Blend,tol: Tol) -> bool {
    screwed_overlap(a,b,tol).is_some_and(|o| o.shared > 0.)
}

/// How much of the screw's turn two sheets of one circle under one screw share (`screwed_overlap`),
/// in the turns of the first's screw, a radian at a time, from the first's circle.
struct Overlap {
    /// What they share: nought where they abut, within the turn `tol` makes at the circle's reach
    /// from the axis; below it where they stand apart.
    shared: f64,
    /// The turns the first covers, `[0, A₁]` either way round.
    mine: [f64;2],
    /// The turns the second covers, `[−T, A₂ − T]` either way round, `T` the turn that lifts its
    /// circle onto the first's.
    theirs: [f64;2],
}

/// **Two sheets of one circle under one screw** — a level circle's (`Blend::level_circle`) or a
/// ball's pipe's (`Blend::pipe`) — read in the turns of the first's screw (`Overlap`): the screws'
/// axes along one line either way (a screw about `−k` turning the other way), the same pitch and
/// radius, and the second's circle carried by the turn `T` that lifts its centre to the first's
/// height the first's circle. `None` where they are not.
fn screwed_overlap(a: &super::blend::Blend,b: &super::blend::Blend,tol: Tol) -> Option<Overlap> {
    use super::geom::Carry;
    // each one's screw a radian at a time (its centre, unit axis and pitch), its turn about that
    // axis, and its circle's frame and radius
    let read = |x: &super::blend::Blend| -> Option<(V,V,f64,f64,Frame,f64)> {
        if let Some(c) = x.level_circle() { return (c.angle != 0.).then(|| (c.centre,c.axis,c.rise/c.angle,c.angle,c.frame,c.r)) }
        let p = x.pipe()?;
        let (Carry::Screw {center,axis:k,advance:pitch,..},Carry::Screw {axis,angle,..}) = (p.radian()?,x.carry) else { return None };
        Some((center,k,pitch,angle*dot(axis,k).signum(),p.frame,p.r))
    };
    let ((c1,k1,pitch1,a1,f1,r1),(c2,k2,pitch2,a2,f2,r2)) = (read(a)?,read(b)?);
    let perp = |x: V| sub(x,scale(k1,dot(x,k1)));
    if norm(cross(k1,k2)) > part::PARALLEL || norm(perp(sub(c2,c1))) > tol.length() || (pitch1-pitch2).abs() > part::ROUNDED*pitch1.abs()
        || (r1-r2).abs() > tol.length() || pitch1 == 0. { return None }
    // the turn that lifts the second's circle to the first's: the same circle there
    let turn = dot(sub(f1.o,f2.o),k1)/pitch1;
    let screw = Carry::Screw {center:c1,axis:k1,angle:turn,advance:pitch1*turn};
    if norm(sub(screw.at(f2.o,1.),f1.o)) > tol.length() || norm(cross(screw.dir(f2.z,1.),f1.z)) > part::ALIGNED { return None }
    let a2 = a2*dot(k1,k2).signum();
    let (mine,theirs) = ([a1.min(0.),a1.max(0.)],[a2.min(0.)-turn,a2.max(0.)-turn]);
    let slack = tol.length()/(norm(perp(sub(f1.o,c1)))+r1).dhypot(pitch1);
    let shared = mine[1].min(theirs[1])-mine[0].max(theirs[0]);
    Some(Overlap {shared:if shared.abs() <= slack { 0. } else { shared },mine,theirs})
}

/// **The sheet any circle screws into meets a cylinder about the screw's axis in helices** (#721
/// F2c5: a ball's great circle square to its centre's velocity, leaning wherever the screw climbs):
/// the screw keeps each point's distance from its axis, so the meeting is the helices of the
/// circle's points at the cylinder's radius, the roots of `|ρ(θ)|² − R²` round the circle — a
/// trigonometric polynomial of degree two, four roots at most — isolated by its enclosures, written
/// once over `Num` (`util::isolate`, #814), a touch where it only reaches nought (the circle tangent to the
/// cylinder) placed where its derivative changes sign. `None` for any other sheet or cylinder.
pub(crate) fn screwed_circle_round(blend: &std::sync::Arc<super::blend::Blend>,cy: &Frame,big: f64,tol: Tol) -> Option<Vec<Curve>> {
    let super::geom::Carry::Screw {center,axis,..} = blend.carry else { return None };
    let k = unit(axis);
    if norm(cross(unit(cy.z),k)) > part::PARALLEL { return None }
    let perp = |x: V| sub(x,scale(k,dot(x,k)));
    if norm(perp(sub(cy.o,center))) > tol.length() { return None }
    let (Curve::Circle(f,r),Curve::Circle(..)) = (&blend.a,&blend.b) else { return None };
    let same = |q: V,p: V| norm(sub(q,p)) <= part::PART*(1.+norm(p));
    let span = blend.ta[1]-blend.ta[0];
    if !(0..3).all(|i| same(blend.b.point(blend.tb[0]+(blend.tb[1]-blend.tb[0])*i as f64/2.),blend.a.point(blend.ta[0]+span*i as f64/2.))) { return None }
    let r = r.abs();
    let u_of = |th: f64| blend.u_of_angle(th);
    // `|d|² − R²`, `d = (o − c)⊥ + r cos θ x⊥ + r sin θ y⊥` the circle's offset from the axis: a
    // line screwed against a round (`LineRound`) with no run, written once over `Num` and isolated by
    // its enclosures (#814)
    let formula = crate::util::isolate::Written(LineRound {w0:perp(sub(f.o,center)),m:[0.;3],c0:scale(perp(scale(f.x,r)),-1.),
        kc0:scale(perp(scale(f.y,r)),-1.),turn:[0.,1.],r:big});
    let (g,dg) = (|th: f64| { use crate::util::isolate::Function; formula.at(th).0 },|th: f64| { use crate::util::isolate::Function; formula.at(th).1 });
    let tau = std::f64::consts::TAU;
    // the circle within the tolerance of the cylinder at `th`, and the angle the tolerance spans
    let on = |th: f64| g(th).abs() <= 2.*big*tol.length();
    let step = tol.length()/r.max(part::NOUGHT);
    let found: Vec<f64> = crate::util::isolate::roots(&formula,[0.,tau],tol.root()/r.max(part::NOUGHT),&on).ok()?
        .into_iter().map(|x| x.at).collect();
    // a run of roots the circle keeps within the tolerance of the cylinder between is one helix
    // (#780 R2's rule, `query::settled`): a double root rounding parts into several a hair apart —
    // a ball's great circle tangent to the cylinder its outer equator screws round, four roots
    // within 5e-8 rad (#780 C1) — is the one helix the sheet touches the cylinder along, and read
    // four times it left the faces it bounds unclosed. A touch is placed where `g'` changes sign
    // across the run, a simple root of it settled to rounding (the run's middle only stands within
    // the square root of rounding of a double root: 2.6e-7 off, where the helix, the cylinder's rim
    // and the pipe's meeting with the rim's plane all touch at its start); a lone crossing where it
    // was found
    let pad = step.min(DOUBLE_ROOT_PAD);
    let mut roots: Vec<f64> = found.chunk_by(|&x,&y| (y-x)*r <= tol.length() || (1..4).all(|j| on(x+(y-x)*j as f64/4.))).map(|run| {
        let (first,last) = (run[0],run[run.len()-1]);
        let (a,b) = (first-pad,last+pad);
        let (da,db) = (dg(a),dg(b));
        let crossing = run.len() == 1 && g(a)*g(b) < 0.;
        if !crossing && da*db < 0. { crate::util::roots::bracketed_root(|t| Some(dg(t)),a,da,b,db,DOUBLE_ROOT*b.abs().max(1.)) }
        else { 0.5*(first+last) }
    }).collect();
    // the circle closes: a root at its end is the one at its start
    if roots.len() > 1 && (roots[roots.len()-1]-tau-roots[0]).abs()*r <= tol.length() { roots.pop(); }
    Some(roots.into_iter().map(|th| crate::blend::Iso::curve(blend.clone(),u_of(th))).collect())
}

/// **The sheet any circle screws into meets a plane square to the screw's axis**, in closed form
/// (#721 F2c5: a ball's pipe against a level plane through it): the screw lifts every point alike, so
/// the circle's point at `u` reaches the plane at the `v` its height gives, `v(u) = (h − z(u))/rise`,
/// and the meeting is `S(u, v(u))` over the runs of `u` where that `v` is on the sheet — written in
/// closed form at points dense where the run ends and wherever the point turns, and handed over as a
/// traced meeting. `None` for any other sheet or plane.
fn screwed_circle_level(sheet: &Surface,blend: &std::sync::Arc<super::blend::Blend>,pl: &Frame,tol: Tol) -> Option<Vec<Curve>> {
    let super::geom::Carry::Screw {center,axis,advance,..} = blend.carry else { return None };
    let k = unit(axis);
    if norm(cross(unit(pl.z),k)) > part::PARALLEL || blend.level_circle().is_some() { return None }
    let (Curve::Circle(..),Curve::Circle(..)) = (&blend.a,&blend.b) else { return None };
    let same = |q: V,p: V| norm(sub(q,p)) <= part::PART*(1.+norm(p));
    if !(0..3).all(|i| same(blend.d1([i as f64/2.,1.]).0,blend.carry.at(blend.d1([i as f64/2.,0.]).0,1.))) { return None }
    let rise = advance*dot(axis,k);
    if rise == 0. { return None }
    let h = dot(sub(pl.o,center),k);
    let v_of = |u: f64| (h-dot(sub(blend.d1([u,0.]).0,center),k))/rise;
    let slack = tol.length()/rise.abs();
    let on = |u: f64| (-slack..=1.+slack).contains(&v_of(u));
    let point = |u: f64| blend.d1([u,v_of(u).clamp(0.,1.)]).0;
    const N: usize = 2048;
    let us: Vec<f64> = (0..=N).map(|i| i as f64/N as f64).collect();
    let ok: Vec<bool> = us.iter().map(|&u| on(u)).collect();
    // a closed circle whose every point reaches the plane: one loop
    if ok.iter().all(|&o| o) {
        let mut pts: Vec<V> = us.iter().map(|&u| point(u)).collect();
        pts[N] = pts[0];
        return Some(vec![Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(sheet.clone(),Surface::Plane(*pl),pts,true)))])
    }
    // runs of `u` (round the circle, from where it leaves the sheet), each end refined
    let start = (0..N).find(|&i| !ok[i])?;
    let mut out = Vec::new();
    let mut i = 0;
    while i < N {
        let j = (start+i)%N;
        if !ok[j] { i += 1; continue }
        let first = i;
        while i < N && ok[(start+i)%N] { i += 1 }
        // a run's end where its `v` reaches the sheet's edge, not the tolerance past it: there the
        // meeting ends at the vertex where the edge's circle crosses the plane, on both (#791: the
        // tolerance past, clamped onto that circle, it stood a millionth off the plane, where it, a
        // cylinder's rim and the helix the sheet touches that cylinder along all touch); a run
        // wholly within the tolerance past the edge (a graze) is read to the tolerance
        let refine = |inside: f64,outside: f64| {
            let (lo,hi) = if (0.0..=1.).contains(&v_of(inside)) { (0.,1.) } else { (-slack,1.+slack) };
            crate::util::roots::bisect(inside,outside,|a,b| 0.5*(a+b),|a,b| { let m = 0.5*(a+b); m != a && m != b },
                |m| (lo..=hi).contains(&v_of(m))).0
        };
        let at = |n: usize| { let x = (start+n) as f64/N as f64; x };
        let (u0,u1) = (refine(at(first),at(first)-1./N as f64),refine(at(i-1),at(i)));
        let mut run: Vec<f64> = vec![u0];
        run.extend((1..24).map(|q| u0+(at(first)-u0)*0.5f64.dpowi(24-q)).filter(|&u| u > u0 && u < at(first)));
        run.extend((first..i).map(at).filter(|&u| u > u0 && u < u1));
        run.extend((1..24).rev().map(|q| u1-(u1-at(i-1))*0.5f64.dpowi(24-q)).filter(|&u| u > at(i-1) && u < u1));
        run.push(u1);
        run.sort_by(f64::total_cmp);
        run.dedup();
        let pts: Vec<V> = run.iter().map(|&u| point(u.rem_euclid(1.))).collect();
        if pts.len() >= 2 && norm(sub(pts[0],pts[pts.len()-1])) > tol.length() || pts.len() > 2 {
            out.push(Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(sheet.clone(),Surface::Plane(*pl),pts,false))));
        }
    }
    Some(out)
}

/// **Where two stretches of one ball's pipe meet** (#780 L1, X5: a ball screwed through more than a
/// turn at a lead short of its diameter, its pipe entered stretch by stretch, each meeting itself
/// nowhere): where they abut, at the circle they share; and wherever the pipe comes back onto
/// itself between them, along the helices of the start circle's points the screw carries another
/// of its points onto, a turn and more on (`Pipe::returns`), each `on`'s rail there
/// (`blend::Iso`) — the turns between the two stretches' held clear of the half turn about nought,
/// where only the pipe's own points stand (the circle clear of the axis, `Pipe::spread`). `None`
/// for any other two sheets, two stretches sharing some of the screw's turn (one surface), or where
/// the search gave up.
fn pipes_meeting(on: &std::sync::Arc<super::blend::Blend>,by: &super::blend::Blend,tol: Tol) -> Option<Vec<Curve>> {
    let p = on.pipe()?;
    by.pipe()?;
    let Overlap {shared,mine,theirs} = screwed_overlap(on,by,tol)?;
    if shared > 0. { return None }
    p.spread()?;
    let mut out = Vec::new();
    if shared == 0. {
        // abutting: the circle where one ends and the other starts
        let screw = p.radian()?;
        let at = if (mine[1]-theirs[0]).abs() <= (mine[0]-theirs[1]).abs() { mine[1] } else { mine[0] };
        out.push(Curve::Circle(Frame::new(screw.at(p.frame.o,at),screw.dir(p.frame.z,at),screw.dir(p.frame.x,at)),p.r));
    }
    // `t = φ₂ − φ₁`, `φ₁` on `on`, `φ₂` on `by`, outside the half turn either side of nought
    let [lo,hi] = [theirs[0]-mine[1],theirs[1]-mine[0]];
    let (half,tau) = (std::f64::consts::PI,std::f64::consts::TAU);
    let mut feet: Vec<f64> = Vec::new();
    for range in [[lo,hi.min(-half)],[lo.max(half),hi]] {
        if !(range[1] > range[0]) { continue }
        // (one foot may meet the helices of several points: its rail once)
        for [th1,..] in p.returns(range,tol.length())? {
            if !feet.iter().any(|&f| { let d = (f-th1).rem_euclid(tau); d.min(tau-d)*p.r <= tol.length() }) { feet.push(th1) }
        }
    }
    out.extend(feet.into_iter().map(|th| crate::blend::Iso::curve(on.clone(),on.u_of_angle(th))));
    Some(out)
}

/// **A ball's pipe meets a plane holding one of its circles** (#780 L1, X5: the plane where one
/// stretch of a pipe entered stretch by stretch ends and the next starts), in closed form: that
/// circle, whole, and wherever else the plane cuts the pipe, its line in the plane of each carried
/// circle meeting the circle, `r n·x_v cos θ + r n·y_v sin θ = h − n·c_v` (`circle_branches`, as a
/// level circle's sheet meets any plane), run into the held circle at its limit. The circle's plane
/// turns with the screw at a fixed lean to its axis, so it is the plane's at most once a turn: where
/// its normal, turned on, is the plane's (either way) and its centre on the plane. `None` for any
/// other sheet, or a plane holding none of the pipe's circles.
fn pipe_plane(sheet: &Surface,blend: &std::sync::Arc<super::blend::Blend>,pl: &Frame,tol: Tol) -> Option<Vec<Curve>> {
    use super::geom::Carry;
    let pipe = blend.pipe()?;
    let Carry::Screw {axis,angle,..} = blend.carry else { return None };
    let k = unit(axis);
    let f = pipe.frame;
    let n = unit(pl.z);
    let perp = |x: V| sub(x,scale(k,dot(x,k)));
    // the turns at which the circle's normal is the plane's, either way (both pass for a plane
    // square to the axis), and its centre on it
    let mut coincide: Vec<f64> = Vec::new();
    for s in [1.,-1.] {
        let m = scale(n,s);
        if (dot(m,k)-dot(f.z,k)).abs() > part::ALIGNED { continue }
        let (zp,mp) = (perp(f.z),perp(m));
        if norm(zp) <= part::LENGTH_NOUGHT || norm(mp) <= part::LENGTH_NOUGHT { continue }
        // (`k` parts matched and both unit, the turn about `k` carrying one's square part onto the
        // other's carries one onto the other)
        let phi = dot(k,cross(zp,mp)).datan2(dot(zp,mp));
        let reach = (angle.abs()/std::f64::consts::TAU).ceil() as i64+1;
        for turns in -reach..=reach {
            // (the carry turns `angle` a unit of `v` about its axis, read as unit)
            let v = (phi+std::f64::consts::TAU*turns as f64)/angle;
            if !(-part::PARAM_NOUGHT..=1.+part::ROUNDED).contains(&v) { continue }
            let v = v.clamp(0.,1.);
            if (dot(n,blend.carry.at(f.o,v))-dot(n,pl.o)).abs() <= tol.length() && !coincide.iter().any(|&w| (w-v).abs() <= part::PARALLEL) { coincide.push(v) }
        }
    }
    if coincide.is_empty() { return None }
    let mut out: Vec<Curve> = coincide.iter().map(|&v| {
        let c = &blend.carry;
        Curve::Circle(Frame::new(c.at(f.o,v),c.dir(f.z,v),c.dir(f.x,v)),pipe.r)
    }).collect();
    out.extend(plane_branches(sheet,blend,&f,pipe.r,pl,&coincide));
    Some(out)
}

/// **The plane `pl` cut from a circle's sheet under a screw, level by level**: the circle of radius
/// `r` in `f` (its plane `f`'s `x` and `y`) carried to each `v` meets the plane's line in its plane
/// where `r n·x_v cos θ + r n·y_v sin θ = h − n·c_v` (`circle_branches`), run into the `coincide`
/// heights, where the circle lies in the plane, at their limit. A level circle's sheet against any
/// plane, a ball's pipe against one holding one of its circles.
fn plane_branches(sheet: &Surface,blend: &super::blend::Blend,f: &Frame,r: f64,pl: &Frame,coincide: &[f64]) -> Vec<Curve> {
    let (n,carry) = (unit(pl.z),&blend.carry);
    let h = dot(n,pl.o);
    let circle_at = |v: f64| (carry.at(f.o,v),carry.dir(f.x,v),carry.dir(f.y,v));
    let coefficients = |v: f64| { let (c,x,y) = circle_at(v); (r*dot(n,x),r*dot(n,y),h-dot(n,c)) };
    let point = |th: f64,v: f64| { let (c,x,y) = circle_at(v); let (sn,cs) = th.dsin_cos(); add(c,add(scale(x,r*cs),scale(y,r*sn))) };
    circle_branches(&coefficients,coincide,&point,&|pts,closed| Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(sheet.clone(),Surface::Plane(*pl),pts,closed))))
}

/// **A ball touching the pipe its great circle screws into, round that circle** (#721 F2c5: a ball
/// under a screw touches round its great circle square to its centre's velocity, which the screw
/// carries into the helical pipe about its centre's path; the ball at either end pose touches the
/// pipe round the circle there). The blend of a circle and itself carried by a screw, and a ball of
/// its radius about the circle's centre carried to the blend's start or end: that circle, or none.
fn pipe_end(blend: &super::blend::Blend,centre: V,r: f64,tol: Tol) -> Option<Curve> {
    let super::geom::Carry::Screw {..} = blend.carry else { return None };
    let (Curve::Circle(f,rad),Curve::Circle(..)) = (&blend.a,&blend.b) else { return None };
    if (rad.abs()-r).abs() > tol.length() { return None }
    let same = |q: V,p: V| norm(sub(q,p)) <= part::PART*(1.+norm(p));
    let span = blend.ta[1]-blend.ta[0];
    if !(0..3).all(|i| same(blend.b.point(blend.tb[0]+(blend.tb[1]-blend.tb[0])*i as f64/2.),blend.a.point(blend.ta[0]+span*i as f64/2.))) { return None }
    [0.,1.].into_iter().find(|&v| norm(sub(blend.carry.at(f.o,v),centre)) <= tol.length()).map(|v|
        Curve::Circle(Frame::new(blend.carry.at(f.o,v),blend.carry.dir(f.z,v),blend.carry.dir(f.x,v)),r))
}

/// **Where the sheet a level circle screws into meets a surface the screw's axis runs along**, in
/// closed form (a round tool's rim under a screw, #721 F2c5): the blend of a circle square to the
/// screw's axis and itself carried by the screw, `S(u, v) = carry_v(c + r (cos θ x + sin θ y))`. At
/// each `v` the circle is level, so it meets
/// - a plane square to the axis only at the `v` that lifts it there, whole: that circle;
/// - a cylinder about the screw's axis where its points stand at the cylinder's radius, the same at
///   every `v` (the screw keeps the distance): `A cos θ + B sin θ = C`, helices (`blend::Iso`), one
///   where the circle touches it;
/// - a cylinder about another line along the axis (the tool's own side at an end pose), or a cone
///   about any line along it (a frustum's side, its radius `R(v)` the cone's at the height the
///   circle has climbed to, #780 C2), where the two circles of that level meet,
///   `A(v) cos θ + B(v) sin θ = C(v)`, `A, B = 2 r d·x_v, 2 r d·y_v`,
///   `C = R² − |d|² − r²`, `d` the offset of their centres: two branches `θ±(v)` over the `v` where
///   `|C| ≤ √(A² + B²)`, joining where they turn (the circles touching) and ending at the `v` where
///   the circle is the cylinder's own section (the whole circle on both), at its points along the
///   centre's way there. Its points are written in closed form and handed over as a traced meeting
///   (`Traced`, its chords pulled onto both), so no near touch is traced.
/// `None` for any other blend or surface: traced.
fn screwed_circle_meeting(sheet: &Surface,blend: &std::sync::Arc<super::blend::Blend>,other: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    use super::geom::{Carry,Traced};
    let (center,k,angle,rise,f,r) = screwed_circle(blend)?;
    let perp = |x: V| sub(x,scale(k,dot(x,k)));
    let circle_at = |v: f64| (blend.carry.at(f.o,v),blend.carry.dir(f.x,v),blend.carry.dir(f.y,v));
    let point = |th: f64,v: f64| { let (c,x,y) = circle_at(v); let (sn,cs) = th.dsin_cos(); add(c,add(scale(x,r*cs),scale(y,r*sn))) };
    // the blend's `u` of the circle's angle `θ`
    let u_of = |th: f64| blend.u_of_angle(th);
    match *other {
        Surface::Defined(_,ref d) if let Some(other_blend) = d.shared::<super::blend::Blend>() => {
            let other_blend = &other_blend;
            // another circle the same screw carries: where this circle's points lie on it, the other's
            // circle screwed to this one's height, each such point's helix
            // (two stretches of one circle's sheet standing apart along the screw meet nowhere)
            if screwed_overlap(blend,other_blend,tol).is_some_and(|o| o.shared <= 0.) { return Some(vec![]) }
            let (c2,k2,a2,r2,f2,rad2) = screwed_circle(other_blend)?;
            let off = sub(c2,center);
            if norm(cross(k,k2)) > part::PARALLEL || norm(sub(off,scale(k,dot(off,k)))) > tol.length() || rise == 0. || r2 == 0.
                || (rise/angle-r2/a2).abs() > part::ROUNDED*(rise/angle).abs() { return None }
            let pitch = rise/angle;
            let turn = dot(sub(f.o,f2.o),k)/pitch;
            let screw = Carry::Screw {center,axis:k,angle:turn,advance:pitch*turn};
            let o2 = screw.at(f2.o,1.);
            let d = perp(sub(f.o,o2));
            // |d + r (cos θ x + sin θ y)| = rad2: `2 r d·x cos θ + 2 r d·y sin θ = rad2² − |d|² − r²`
            let (a,b,c) = (2.*r*dot(d,f.x),2.*r*dot(d,f.y),rad2*rad2-dot(d,d)-r*r);
            let rho = a.dhypot(b);
            if rho <= tol.length()*r { return None }
            let ratio = c/rho;
            let phi = b.datan2(a);
            if (ratio.abs()-1.).abs()*r <= tol.length() { return Some(vec![crate::blend::Iso::curve(blend.clone(),u_of(phi+if ratio < 0. { std::f64::consts::PI } else { 0. }))]) }
            if ratio.abs() > 1. { return Some(vec![]) }
            let w = ratio.dacos();
            Some([phi+w,phi-w].iter().map(|&th| crate::blend::Iso::curve(blend.clone(),u_of(th))).collect())
        }
        Surface::Plane(p) if norm(cross(p.z,k)) <= part::PARALLEL => {
            if rise == 0. { return Some(vec![]) }
            let v = dot(sub(p.o,f.o),k)/rise;
            let slack = tol.length()/rise.abs();
            if !(-slack..=1.+slack).contains(&v) { return Some(vec![]) }
            let (c,x,_) = circle_at(v.clamp(0.,1.));
            let c = add(c,scale(k,dot(sub(p.o,c),k)));
            Some(vec![Curve::Circle(Frame::new(c,f.z,x),r)])
        }
        Surface::Cylinder(cy,_) | Surface::Cone(cy,..) if norm(cross(cy.z,k)) <= part::PARALLEL => {
            // the surface's radius at the height of `c` along its axis: a cylinder's the same at
            // every height, a cone's `r + z tan α` (#780 C2: a cone's own rim, screwed)
            let (r0,slope,cone) = match *other {
                Surface::Cone(_,r0,a) => (r0,a.dtan(),true),
                Surface::Cylinder(_,big) => (big.abs(),0.,false),
                _ => return None,
            };
            let radius = |c: V| r0+dot(sub(c,cy.o),cy.z)*slope;
            // the circle's own frame and its offset from the surface's axis at `v`, and the
            // coefficients there
            let coefficients = |v: f64| {
                let (c,x,y) = circle_at(v);
                let (d,big) = (perp(sub(c,cy.o)),radius(c));
                (2.*r*dot(d,x),2.*r*dot(d,y),big*big-dot(d,d)-r*r)
            };
            if !cone && norm(perp(sub(cy.o,center))) <= tol.length() {
                // coaxial: the same at every `v`, helices
                let (a,b,c) = coefficients(0.);
                let rho = a.dhypot(b);
                if rho <= part::NOUGHT { return Some(vec![]) }
                let ratio = c/rho;
                let phi = b.datan2(a);
                if (ratio.abs()-1.).abs()*r <= tol.length() { return Some(vec![crate::blend::Iso::curve(blend.clone(),u_of(phi+if ratio < 0. { std::f64::consts::PI } else { 0. }))]) }
                if ratio.abs() > 1. { return Some(vec![]) }
                let w = ratio.dacos();
                return Some([phi+w,phi-w].iter().map(|&th| crate::blend::Iso::curve(blend.clone(),u_of(th))).collect())
            }
            // another line along the axis: where the circle is the surface's own section, whole
            let mut out = Vec::new();
            let (q,p0) = (perp(sub(cy.o,center)),perp(sub(f.o,center)));
            let mut coincide: Vec<f64> = Vec::new();
            if (norm(q)-norm(p0)).abs() <= tol.length() && norm(p0) > tol.length() {
                let turn = dot(k,cross(p0,q)).datan2(dot(p0,q));
                for n in -2..=2 {
                    let v = (turn+std::f64::consts::TAU*n as f64)/angle;
                    if (-part::PARAM_NOUGHT..=1.+part::ROUNDED).contains(&v) && (radius(circle_at(v.clamp(0.,1.)).0)-r).abs() <= tol.length() {
                        let v = v.clamp(0.,1.);
                        coincide.push(v);
                        let (c,x,_) = circle_at(v);
                        out.push(Curve::Circle(Frame::new(c,f.z,x),r));
                    }
                }
            }
            out.extend(circle_branches(&coefficients,&coincide,&point,&|pts,closed| Curve::Traced(
                std::sync::Arc::new(Traced::new(sheet.clone(),other.clone(),pts,closed)))));
            Some(out)
        }
        // any other plane: its line in each level meets the level circle
        Surface::Plane(p) => Some(plane_branches(sheet,blend,&f,r,&p,&[])),
        _ => None,
    }
}

/// **The branches of a level circle's meeting under a screw**, `A(v) cos θ + B(v) sin θ = C(v)` over
/// the sheet's `v` (`coefficients`), through the circle's exact points `point(θ, v)` at
/// `θ = atan2(B, A) ± acos(C/ρ)` (`branches`): each between two where either root turns by more than
/// `π/1024`, and each end at one of the `coincide` heights, where the circle is wholly the other
/// surface's, at its limit there: the roots of the coefficients' rates, read across it (`(A, B, C)`
/// grow from nothing there, so a one-sided reading leans by the hair) — on a cylinder the circle's
/// points square to the centre's way, where `C` grows as the square of the way; on a cone, whose
/// radius runs with the height, turned off them to where its normal is square to the screw's
/// velocity (#780 C2: the feet of its contact rulings, where the sheet touches it).
fn circle_branches(coefficients: &dyn Fn(f64) -> (f64,f64,f64),coincide: &[f64],point: &dyn Fn(f64,f64) -> V,
    traced: &dyn Fn(Vec<V>,bool) -> Curve) -> Vec<Curve> {
    const STEP: f64 = std::f64::consts::PI/1024.;
    let hair = ANGLE_HAIR;
    let angles = |(a,b,c): (f64,f64,f64)| { let (phi,w) = (b.datan2(a),(c/a.dhypot(b).max(part::NOUGHT)).clamp(-1.,1.).dacos()); [phi+w,phi-w] };
    let roots = |v: f64| { let (a,b,c) = coefficients(v); (a.dhypot(b) > 0.).then(|| angles((a,b,c))) };
    // a touch, `|C| = ρ`, is real whichever way the last bits of `ρ` and `C` round: the circle's
    // two roots one there, not a turn on one machine and the sheet's edge on another
    let real = |v: f64| { let (a,b,c) = coefficients(v); let rho = a.dhypot(b); rho > 0. && c.abs()-rho <= 8.*f64::EPSILON*rho.max(c.abs()) };
    let limit = |w: f64,side: f64| {
        let ((a1,b1,c1),(a0,b0,c0)) = (coefficients(w+hair),coefficients(w-hair));
        Some(angles((side*(a1-a0),side*(b1-b0),side*(c1-c0))))
    };
    let apart = |x: f64,y: f64,_: f64,_: f64| { let d = (y-x).rem_euclid(std::f64::consts::TAU); d.min(std::f64::consts::TAU-d) > STEP };
    branches(&Branches {roots:&roots,real:&real,point:&|th,v| Some(point(th,v)),apart:&apart,coincide,limit:&limit,hair},traced)
}

/// What a meeting read as two roots along a sheet's `v` is (`branches`): `roots(v)`, the two (each
/// branch at its own index), read where `real(v)` says they are (and clamped a rounding past);
/// `point(x, v)`, the meeting's point at root `x`, or
/// none past the sheet's reach; `apart(x, y, v, w)`, whether one branch's points at two samples
/// stand a step apart; the `coincide` heights, where the meeting is a whole curve of both (a circle
/// one surface's section, a ruling the other holds), kept clear of by `hair`; and `limit(w, side)`,
/// the roots a branch ends at there, approached from `side`.
struct Branches<'a> {
    roots: &'a dyn Fn(f64) -> Option<[f64;2]>,
    real: &'a dyn Fn(f64) -> bool,
    point: &'a dyn Fn(f64,f64) -> Option<V>,
    apart: &'a dyn Fn(f64,f64,f64,f64) -> bool,
    coincide: &'a [f64],
    limit: &'a dyn Fn(f64,f64) -> Option<[f64;2]>,
    hair: f64,
}

/// **A meeting's branches over a sheet's `v`** (a level circle's under a screw, a screwed line's
/// against a cone), as traced curves (`traced`) through their exact points: runs of `v` over which
/// the two roots stand, each end a turn where they join (refined by bisection), the sheet's edge,
/// or a coincidence — kept clear of it by a hair, the samples drawn in ever closer to it, and ended
/// at its limit; points added between two where either branch's stand a step apart; a branch cut
/// where its point leaves the sheet's reach.
fn branches(m: &Branches,traced: &dyn Fn(Vec<V>,bool) -> Curve) -> Vec<Curve> {
    const N: usize = 2048;
    // how many halvings deep the points are drawn in toward a turn or an end where the roots meet,
    // where they part as a square root: a chord there short enough that its sag, quadratic in it,
    // stands far below the roots' parting, linear in it
    const DEEP: usize = 32;
    let Branches {roots,real:defined,point,apart,coincide,limit,hair} = *m;
    let mut out = Vec::new();
    let near_coincidence = |v: f64| coincide.iter().any(|&w| (w-v).abs() <= hair);
    let vs: Vec<f64> = (0..=N).map(|i| i as f64/N as f64).collect();
    let ok: Vec<bool> = vs.iter().map(|&v| !near_coincidence(v) && defined(v)).collect();
    let refine = |inside: f64,outside: f64| -> f64 {
        let (mut a,mut b) = (inside,outside);
        for _ in 0..60 { let m = 0.5*(a+b); if defined(m) { a = m } else { b = m } }
        a
    };
    // a branch's end at a coincidence: its limit there
    let end_at = |v: f64,k: usize| -> Option<V> {
        let w = *coincide.iter().find(|&&w| (w-v).abs() <= 2.*hair)?;
        let side = if v < w { -1. } else { 1. };
        point(limit(w,side)?[k],w)
    };
    let mut i = 0;
    while i <= N {
        if !ok[i] { i += 1; continue }
        let start = i;
        while i < N && ok[i+1] { i += 1 }
        let end = i;
        i += 1;
        let lo_v = if start > 0 && !near_coincidence(vs[start-1]) { Some(refine(vs[start],vs[start-1])) } else { None };
        let hi_v = if end < N && !near_coincidence(vs[end+1]) { Some(refine(vs[end],vs[end+1])) } else { None };
        let coincident = |i: usize| coincide.iter().copied().find(|&w| (w-vs[i]).abs() <= hair+1./N as f64);
        let lo_w = if start > 0 && near_coincidence(vs[start-1]) { coincident(start-1) } else { None };
        let hi_w = if end < N && near_coincidence(vs[end+1]) { coincident(end+1) } else { None };
        let v0 = lo_v.or(lo_w.map(|w| w+hair)).unwrap_or(vs[start]);
        let v1 = hi_v.or(hi_w.map(|w| w-hair)).unwrap_or(vs[end]);
        // the stretch's samples, ends included
        let mut stretch: Vec<f64> = vec![v0];
        if let Some(w) = lo_w { stretch.extend((1..24).map(|j| w+(vs[start]-w)*0.5f64.dpowi(24-j)).filter(|&v| v > v0 && v < vs[start])) }
        stretch.extend(vs[start..=end].iter().copied().filter(|&v| v > v0 && v < v1));
        if let Some(w) = hi_w { stretch.extend((1..24).rev().map(|j| w-(w-vs[end])*0.5f64.dpowi(24-j)).filter(|&v| v > vs[end] && v < v1)) }
        // and beside a turn, where the roots part as the square root of the way from it
        if let Some(t) = lo_v { stretch.extend((1..DEEP).map(|j| t+(vs[start]-t)*0.5f64.dpowi((DEEP-j) as i32)).filter(|&v| v > v0 && v < vs[start])) }
        if let Some(t) = hi_v { stretch.extend((1..DEEP).rev().map(|j| t-(t-vs[end])*0.5f64.dpowi((DEEP-j) as i32)).filter(|&v| v > vs[end] && v < v1)) }
        // and toward the sheet's own edge, where the roots may meet as at a turn (two tori's crossing
        // circles touching at the top of their tubes)
        if lo_v.is_none() && lo_w.is_none() && start < end { stretch.extend((1..DEEP).map(|j| v0+(vs[start+1]-v0)*0.5f64.dpowi((DEEP-j) as i32)).filter(|&v| v > v0 && v < vs[start+1])) }
        if hi_v.is_none() && hi_w.is_none() && start < end { stretch.extend((1..DEEP).rev().map(|j| v1-(v1-vs[end-1])*0.5f64.dpowi((DEEP-j) as i32)).filter(|&v| v > vs[end-1] && v < v1)) }
        stretch.sort_by(f64::total_cmp);
        stretch.dedup();
        stretch.push(v1);
        // and between two where either branch's points stand a step apart (a chord a traced curve's
        // integrals read as one stretch)
        let turned = |a: f64,b: f64| match (roots(a),roots(b)) { (Some(x),Some(y)) => (0..2).any(|k| apart(x[k],y[k],a,b)),_ => false };
        let mut fine: Vec<f64> = vec![stretch[0]];
        for w in stretch.windows(2) {
            let mut todo = vec![(w[0],w[1],0)];
            while let Some((a,b,depth)) = todo.pop() {
                if depth < 16 && turned(a,b) { let m = 0.5*(a+b); todo.push((m,b,depth+1)); todo.push((a,m,depth+1)); }
                else { fine.push(b) }
            }
        }
        let stretch = fine;
        // each branch's points, `None` where it stands past the sheet's reach, and where it leaves
        // or comes into the reach between two samples, the point there, found by halving: a run of
        // the trace ends at the reach's edge, not short of it by up to a sample's step
        let branch_pts = |k: usize| -> Vec<Option<V>> {
            let at = |v: f64| roots(v).and_then(|r| point(r[k],v));
            let mut pts: Vec<Option<V>> = Vec::with_capacity(stretch.len()+2);
            let mut last: Option<(f64,bool)> = None;
            for &v in &stretch {
                let Some(r) = roots(v) else { continue };
                let p = point(r[k],v);
                if let Some((w,was)) = last.filter(|&(_,was)| was != p.is_some()) {
                    let (inside,outside) = if was { (w,v) } else { (v,w) };
                    let (inside,_) = crate::util::roots::bisect(inside,outside,|a,b| 0.5*(a+b),
                        |a,b| { let m = 0.5*(a+b); m != a && m != b },|m| at(m).is_some());
                    if inside != w && inside != v { pts.push(at(inside)) }
                }
                last = Some((v,p.is_some()));
                pts.push(p);
            }
            if let Some(p) = end_at(v0,k) { pts.insert(0,Some(p)) }
            if let Some(p) = end_at(v1,k) { pts.push(Some(p)) }
            pts
        };
        let (plus,minus) = (branch_pts(0),branch_pts(1));
        // turning at an end, the two are one curve through the turn; at both, one loop
        let curves: Vec<Vec<Option<V>>> = match (lo_v.is_some(),hi_v.is_some()) {
            (true,false) => { let mut pts: Vec<Option<V>> = minus.iter().rev().copied().collect(); pts.extend(plus.iter().skip(1)); vec![pts] }
            (_,true) => { let mut pts = plus; pts.extend(minus.iter().rev().skip(1)); vec![pts] }
            (false,false) => vec![plus,minus],
        };
        let closed = lo_v.is_some() && hi_v.is_some();
        for pts in curves {
            let whole = pts.iter().all(Option::is_some);
            for run in pts.split(Option::is_none) {
                let run: Vec<V> = run.iter().flatten().copied().collect();
                if run.len() >= 2 { out.push(traced(run,closed && whole)) }
            }
        }
    }
    out
}

/// A central conic's arc over `span` of its parameter as one rational quadratic B-spline of `n`
/// equal stretches: each its ends on the curve (`at`) and its middle pole the curve's point at its
/// middle pushed out from the `centre` by `1 / w(h)`, weighed `w(h)` (`h` the stretch's half; an
/// ellipse's `cos h`, a hyperbola's `cosh h`), exact.
fn conic_arc(centre: V,[a,b]: [f64;2],n: usize,at: &dyn Fn(f64) -> V,w: &dyn Fn(f64) -> f64) -> Option<Curve> {
    let (mut poles,mut weights,mut knots) = (vec![at(a)],vec![1.],vec![0.;3]);
    for k in 0..n {
        let (s0,s1) = (a+(b-a)*k as f64/n as f64,a+(b-a)*(k+1) as f64/n as f64);
        let wk = w(0.5*(s1-s0));
        poles.extend([add(centre,scale(sub(at(0.5*(s0+s1)),centre),1./wk)),at(s1)]);
        weights.extend([wk,1.]);
        knots.extend(vec![(k+1) as f64;if k+1 == n { 3 } else { 2 }]);
    }
    Some(Curve::BSpline(std::sync::Arc::new(super::nurbs::BSpline::rational(2,knots,poles,weights).ok()?)))
}

/// **A plane and a quadric of revolution, met in closed form**: a surface of revolution whose
/// meridian is a conic symmetric about the axis, `ρ² + β z² + γ z + δ = 0` in its frame (the
/// hyperboloid a line turns into, `build`'s and the swept solid's, #721 X6), is a quadric, which a
/// plane meets in a conic: in the plane's coordinates `Q(u, v) = 0`, quadratic, read about its
/// centre on its principal axes as `λ₁ s² + λ₂ t² + F = 0`. An ellipse where `λ₁ λ₂ > 0` (its arcs
/// within the meridian's heights, where it runs past them); where
/// `λ₁ λ₂ < 0` a hyperbola, or its two asymptotes where it stands within `tol` of them (a plane
/// holding a ruling, as a face holding the edge the hyperboloid was turned from does), each branch
/// held to the heights the meridian spans; arcs written exactly as rational quadratics (a stretch
/// `[τa, τb]` of `(a cosh τ, b sinh τ)` its ends and `(a cosh τm, b sinh τm) / cosh δ` weighed
/// `cosh δ`, `δ` its half). `None` — traced — where the meridian is no such conic, or the plane
/// meets it in a parabola or two parallel lines.
fn plane_quadric(pl: &Frame,rf: &Frame,c: &Curve,tol: Tol) -> Option<Vec<Curve>> {
    let Curve::BSpline(m) = c else { return None };
    let cosh = |x: f64| { let e = x.dexp(); 0.5*(e+1./e) };
    let sinh = |x: f64| { let e = x.dexp(); 0.5*(e-1./e) };
    let [t0,t1] = m.domain();
    let local = |t: f64| { let l = rf.local(m.point(t)); [l[0],l[2]] };
    // β, γ, δ through three of the meridian's points, held at more
    let three: Vec<[f64;2]> = [0.1,0.5,0.9].iter().map(|&f| local(t0+(t1-t0)*f)).collect();
    let [beta,gamma,delta] = solve3([0,1,2].map(|i| [three[i][1]*three[i][1],three[i][1],1.]),[0,1,2].map(|i| -three[i][0]*three[i][0]));
    if !(beta.is_finite() && gamma.is_finite() && delta.is_finite()) { return None }
    let samples: Vec<[f64;2]> = (0..=16).map(|k| local(t0+(t1-t0)*k as f64/16.)).collect();
    let size = samples.iter().fold(1_f64,|r,p| r.max(p[0].abs()).max(p[1].abs()));
    // how far the quadric misses the meridian's own points, in its own units: what any value of it
    // is known to
    let mut misfit = 0_f64;
    for &[r,z] in &samples {
        let g = r*r+beta*z*z+gamma*z+delta;
        let grad = (4.*r*r+(2.*beta*z+gamma).dpowi(2)).sqrt();
        if !(g.abs() <= part::PART*size*grad.max(part::NOUGHT)) { return None }
        misfit = misfit.max(g.abs());
    }
    let (zlo,zhi) = samples.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(a,b),p| (a.min(p[1]),b.max(p[1])));
    let (zlo,zhi) = (zlo-tol.length(),zhi+tol.length());
    // the plane in the quadric's frame, and Q's coefficients over it
    let (x0,a,b) = (rf.local(pl.o),rf.dir_local(pl.x),rf.dir_local(pl.y));
    let mm = |v: V| [v[0],v[1],beta*v[2]];
    let g: V = add(mm(x0),[0.,0.,0.5*gamma]);
    let (cuu,cuv,cvv) = (dot(a,mm(a)),dot(a,mm(b)),dot(b,mm(b)));
    let (cu,cv,c0) = (dot(a,g),dot(b,g),dot(x0,mm(x0))+gamma*x0[2]+delta);
    let det = cuu*cvv-cuv*cuv;
    let theta = 0.5*(2.*cuv).datan2(cuu-cvv);
    let (sn,cs) = theta.dsin_cos();
    let mut l1 = cuu*cs*cs+2.*cuv*sn*cs+cvv*sn*sn;
    let mut l2 = cuu*sn*sn-2.*cuv*sn*cs+cvv*cs*cs;
    let scale_of = l1.abs().max(l2.abs());
    if !(l1.abs().min(l2.abs()) > part::ROUNDED*scale_of) || !(det.abs() > 0.) { return None }
    // the centre and the constant there
    let w = [-(cvv*cu-cuv*cv)/det,-(cuu*cv-cuv*cu)/det];
    let f = c0+cu*w[0]+cv*w[1];
    let centre = pl.at([w[0],w[1],0.]);
    let (mut e1,mut e2) = (add(scale(pl.x,cs),scale(pl.y,sn)),add(scale(pl.x,-sn),scale(pl.y,cs)));
    if l1*l2 > 0. {
        // an ellipse, a point or nothing
        if f*l1 >= 0. { return Some(vec![]) }
        let (ea,eb) = ((-f/l1).sqrt(),(-f/l2).sqrt());
        let ellipse = Frame::new(centre,pl.z,e1);
        // its height `h₀ + P cos φ + Q sin φ`: whole where that stays within the meridian's, else
        // its arcs within them, each a rational quadratic a quarter turn at most
        let h0 = rf.local(centre)[2];
        let (p,q) = (ea*dot(rf.z,ellipse.x),eb*dot(rf.z,ellipse.y));
        let amp = p.dhypot(q);
        if h0-amp >= zlo && h0+amp <= zhi { return Some(vec![Curve::Ellipse(ellipse,ea,eb)]) }
        if h0+amp < zlo || h0-amp > zhi { return Some(vec![]) }
        let phase = q.datan2(p);
        let mut cuts: Vec<f64> = Vec::new();
        for zb in [zlo,zhi] {
            let c = (zb-h0)/amp;
            if c.abs() < 1. { let d = c.dacos(); cuts.extend([phase-d,phase+d]) }
        }
        let tau = std::f64::consts::TAU;
        let mut cuts: Vec<f64> = cuts.into_iter().map(|x| x.rem_euclid(tau)).collect();
        cuts.sort_by(f64::total_cmp);
        let at = |phi: f64| ellipse.at([ea*phi.dcos(),eb*phi.dsin(),0.]);
        let mut out = Vec::new();
        for i in 0..cuts.len() {
            let (a0,a1) = (cuts[i],if i+1 < cuts.len() { cuts[i+1] } else { cuts[0]+tau });
            let mid = 0.5*(a0+a1);
            let hm = h0+p*mid.dcos()+q*mid.dsin();
            if !(a1-a0 > part::PARAM_NOUGHT) || hm < zlo || hm > zhi { continue }
            let n = ((a1-a0)/std::f64::consts::FRAC_PI_2).ceil().max(1.) as usize;
            out.push(conic_arc(centre,[a0,a1],n,&at,&|h: f64| h.dcos())?);
        }
        return Some(out)
    }
    // the hyperbola's branches open along `e1`: `−F/λ₁ > 0`
    if -f/l1 < 0. { std::mem::swap(&mut l1,&mut l2); std::mem::swap(&mut e1,&mut e2) }
    // a plane through the cone of the quadric's asymptotes — tangent to a hyperboloid, holding its
    // rulings — is so where its constant at the centre is nothing but rounding: the quadric's own
    // misfit, or the cancellation of the terms it sums (a plane holding a ruling exactly leaves
    // `F` some 1e-14, whose square root, the hyperbola's semi-axis, is some 1e-7: no measure of
    // the geometry, and no ground to call the branches apart at a tolerance finer than that, #735)
    let rounding = (4.*misfit).max(ROUNDINGS*f64::EPSILON*(c0.abs()+(cu*w[0]).abs()+(cv*w[1]).abs()));
    if f.abs() <= rounding || (f.abs()/l1.abs().min(l2.abs())).sqrt() <= tol.length() {
        let r = (-l1/l2).sqrt();
        return Some([1.,-1.].map(|k| Curve::Line {p:centre,d:unit(add(e1,scale(e2,k*r)))}).to_vec())
    }
    let (ha,hb) = ((-f/l1).sqrt(),(f/l2).sqrt());
    let height = |p: V| rf.local(p)[2];
    let h0 = height(centre);
    let mut out = Vec::new();
    for sigma in [1.,-1.] {
        let at = |tau: f64| add(centre,add(scale(e1,sigma*ha*cosh(tau)),scale(e2,hb*sinh(tau))));
        // the height along the branch, `h₀ + P cosh τ + Q sinh τ`; where it is each bound, as roots
        // in `e^τ` of a quadratic
        let (p,q) = (sigma*ha*dot(rf.z,e1),hb*dot(rf.z,e2));
        let mut taus: Vec<f64> = Vec::new();
        for zb in [zlo,zhi] {
            let roots = crate::util::roots::quadratic(0.5*(p+q),h0-zb,0.5*(p-q));
            taus.extend(roots.into_iter().filter(|x| *x > 0. && x.is_finite()).map(|x| x.dln()));
        }
        taus.sort_by(f64::total_cmp);
        let inside = |tau: f64| { let h = height(at(tau)); h >= zlo && h <= zhi };
        // a branch running on within the heights for ever is no stretch: traced
        if inside(taus.first().map_or(0.,|t| t-1.)) || inside(taus.last().map_or(0.,|t| t+1.)) { return None }
        for wnd in taus.windows(2) {
            let (ta,tb) = (wnd[0],wnd[1]);
            if !(tb-ta > part::PARAM_NOUGHT) || !inside(0.5*(ta+tb)) { continue }
            // stretches short enough that each weight stays modest
            let n = ((tb-ta)/2.).ceil().max(1.) as usize;
            out.push(conic_arc(centre,[ta,tb],n,&at,&cosh)?);
        }
    }
    Some(out)
}

/// **How far a line may stand off the long ellipse it is read for, as a part of the tolerance**
/// (`plane_cylinder`): a thousandth, nothing beside what an edge is read on its faces to.
const LINED: f64 = 1e-3;

/// What an affine map makes of a cylinder and a plane it carries into space: a length along the
/// cylinder's rulings `ruling` times as long, a distance off the plane `off` times as far; and the
/// tolerance there.
#[derive(Clone,Copy)]
struct Under { ruling: f64,off: f64,tol: Tol }

/// A plane `n·x = h` and a cylinder: lines where the plane runs along the axis (one where it
/// touches), else an ellipse about where the axis pierces it, its minor axis the radius square to
/// both.
fn plane_cylinder(n: V,h: f64,c: &Frame,r: f64,tol: Tol) -> Vec<Curve> { plane_cylinder_under(n,h,c,r,tol,None) }

/// `plane_cylinder` of the preimages of a plane and a cylinder's image under `map`, `tol` the
/// tolerance shrunk by the map's greatest stretch and the map's own beside it (`Under`): how long the
/// ellipse is, and whether the plane touches, are asked of the two in space.
fn plane_cylinder_under(n: V,h: f64,c: &Frame,r: f64,tol: Tol,under: Option<Under>) -> Vec<Curve> {
    let Under {ruling,off,tol:space} = under.unwrap_or(Under {ruling:1.,off:1.,tol});
    let cos = dot(n,c.z);
    // (or so near it that the ellipse is longer than any vertex may stand (`part::FARTHEST`): its
    // parameter read a point of it to no nearer than millimetres, and its start, laid where no edge
    // crossed it, was a vertex 6e13 off, #3DBenchy's rim cut at 1.3e-12 of its sheer's axis)
    let long = r/cos.abs()*ruling;
    let along = cos.abs() <= part::PARALLEL || long > part::FARTHEST;
    // (or so long that its parameter reads a point of it to no nearer than the tolerance, #948)
    if along || f64::EPSILON*long > space.length() {
        let across = norm(cross(c.z,n));
        let dist = (h-dot(n,c.o))/across;
        let e = scale(sub(n,scale(c.z,cos)),1./across);
        let foot = add(c.o,scale(e,dist));
        let w = unit(cross(c.z,n));
        // (touching: by the gap, as for two cylinders)
        match plane2::chord(dist,r,plane2::Touch::Gap(space.on_curve()/off)) {
            plane2::Chord::Miss if along => return vec![],
            // (a plane leaning a hair touches along the ruling as one along the axis does, where
            // with its lean over the part it stands within that gap of it from end to end: the
            // ellipse, a tight turn some 1e11 off, is nothing of the part's. Kept, it was a cut
            // edge of both faces beside the one they do share, and #3DBenchy's roof, its side 3e-12
            // off its rim's round's axis, was refused)
            plane2::Chord::Touch if along || (dist.abs()-r).abs()+cos.abs()/across*space.length()/part::PART/ruling <= space.on_curve()/off =>
                return vec![Curve::Line {p:foot,d:c.z}],
            // each line leaning as the plane does and round the cylinder as the chord's end goes:
            // the ellipse's tangent, off it by the square of what the plane leans over the part,
            // which `tol` says the size of (`geom::tolerance`)
            plane2::Chord::Cross(half) => {
                let slope = cos/across;
                let over = slope*space.length()/part::PART/ruling;
                if along || over*over*r*r/(2.*half.dpowi(3)) <= LINED*tol.length() {
                    let line = |s: f64| Curve::Line {p:add(foot,scale(w,s*half)),
                        d:unit(add(c.z,add(scale(e,-slope),scale(w,s*slope*dist/half))))};
                    return vec![line(1.),line(-1.)]
                }
            }
            _ => {}
        }
    }
    let centre = add(c.o,scale(c.z,(h-dot(n,c.o))/cos));
    let minor = cross(c.z,n);
    let sine = norm(minor);
    if sine <= part::LENGTH_NOUGHT { return vec![Curve::Circle(Frame::new(centre,c.z,c.x),r)] }
    // (its half axes `r` and `r/cos` one number, apart by half the sine's square of `r`, under what
    // a double holds `r` to: a circle, in the plane, and off the cylinder by no more than that. Read
    // as an ellipse, a rim a solve left 1e-11 off square had its round rolled as a canal, fitted,
    // where it is a torus: #3DBenchy's bow, refused)
    if 0.5*sine*sine <= f64::EPSILON {
        let z = scale(n,cos.signum());
        return vec![Curve::Circle(Frame::new(centre,z,unit(sub(c.x,scale(z,dot(c.x,z))))),r)]
    }
    let minor = unit(minor);
    let major = cross(minor,n);
    vec![Curve::Ellipse(Frame::new(centre,cross(major,minor),major),r/cos.abs(),r)]
}

/// **An affine image meets a surface where its preimage meets the surface carried back** (an
/// affine map keeps incidence): a plane's meeting with a sphere's image the image of a circle, an
/// ellipse; any surface's with an image of the same map the image of the two preimages' meeting.
/// The preimages' closed forms are found at the tolerance shrunk by the map's greatest stretch, so
/// a gap they read as a touch is no wider in space, and each curve is carried back
/// (`Curve::mapped`). Where the other, carried back, is still an image (of another map), the two
/// are one where their quadrics are (`affine::Quadric::same`) and traced otherwise. `None` where
/// neither is an image; `Same` or `Traced` alone where only whether they are one is asked (`meet`
/// false, `same`).
fn pulled_back(a: &Surface,b: &Surface,tol: Tol,meet: bool) -> Option<Ssi> {
    let (m,other) = match (a,b) { (Surface::Affine(m),t) | (t,Surface::Affine(m)) => (m,t),_ => return None };
    let back = other.mapped(&m.back).0;
    if matches!(back,Surface::Affine(_)) {
        let one = matches!(other,Surface::Affine(n) if matches!((m.quadric,n.quadric),(Some(p),Some(q)) if p.same(&q,tol.length())));
        if one { return Some(Ssi::Same) }
        let bypassed = crate::util::bypass::current() & Recognised::CrossedCylinders.bit() != 0;
        let met = if meet && !bypassed { between_two_planes(a,b,tol) } else { None };
        return Some(met.map_or(Ssi::Traced,Ssi::Curves))
    }
    let space = tol;
    let tol = tol.length()/m.stretch[1];
    if !meet { return Some(if same(&m.of,&back,tol) { Ssi::Same } else { Ssi::Traced }) }
    // (a plane and a cylinder's image: a shear along the axis, a ramp's of 0.001 degrees, stretches a
    // ruling 57,000 times and not the plane's distance off it)
    let bypassed = crate::util::bypass::current() & Recognised::PlaneCylinder.bit() != 0;
    let met = match (&m.of,&back) {
        (Surface::Cylinder(c,r),Surface::Plane(pl)) if !bypassed => Ssi::Curves(plane_cylinder_under(pl.z,dot(pl.z,pl.o),c,*r,Tol::new(tol),
            Some(Under {ruling:norm(m.map.vector(c.z)),off:1./norm(m.map.normal(pl.z)),tol:space}))),
        _ => intersect(&m.of,&back,tol),
    };
    Some(match met {
        Ssi::Curves(cs) => Ssi::Curves(cs.iter().map(|c| c.mapped(&m.map).0).collect()),
        met => met,
    })
}

/// The linear form `w · a(v)` as one of `v`, `a`'s own part of the map: its transpose's image of `w`.
fn form_through(a: &crate::affine::Affine,w: V) -> V {
    [0,1,2].map(|j| dot([a.m[0][j],a.m[1][j],a.m[2][j]],w))
}

/// A cylinder, round or an affine image of a round one: a point of its axis, the axis's direction
/// (unit), and the two linear forms `a` and `b` its points are `(a · w)² + (b · w)² = 1` by, `w` from
/// the axis; and its widest half axis. `None` where the surface is no cylinder.
fn cylinder_forms(s: &Surface) -> Option<(V,V,[V;2],f64)> {
    match s {
        Surface::Cylinder(c,r) => Some((c.o,unit(c.z),[scale(c.x,1./r),scale(c.y,1./r)],r.abs())),
        Surface::Affine(m) => {
            let (Surface::Cylinder(c,r),Some(crate::affine::Quadric::Cylinder(_,e))) = (&m.of,m.quadric) else { return None };
            let form = |w: V| scale(form_through(&m.back,w),1./r);
            Some((m.map.point(c.o),unit(m.map.vector(c.z)),[form(c.x),form(c.y)],e[0].max(e[1])))
        }
        _ => None,
    }
}

/// **Two cylinders standing between the same two parallel planes meet in two plane sections**
/// (#931), whatever their sections: `n` square to both axes, each is `(n · w / h)² + l(w)² = 1`
/// with `l` linear and nought along its own axis, and where the first terms are one the meeting is
/// `l₁ = ±l₂`, two planes. Two round cylinders of one radius whose axes cross are such a pair
/// (`crossed_cylinders`), and so is a round wall and the oblique one its rim makes, carried along a
/// line: an upright mill plunged and then fed down a ramp, or down one and up the next. Their rim is
/// one of the two sections and an ellipse the other.
///
/// Off by `e`, in half width or between the axes, a section of the one stands off the other by no
/// more than `e` times its widest half axis over `h`; held to the tolerance, and on a lean under
/// `SHALLOW` to it times the lean, as round ones are. `None` where the two are not two cylinders
/// leaning apart, or not between one pair of planes: traced.
fn between_two_planes(s: &Surface,t: &Surface,tol: Tol) -> Option<Vec<Curve>> {
    let ((o,z,a,wide),(p,y,b,broad)) = (cylinder_forms(s)?,cylinder_forms(t)?);
    let lean = cross(z,y);
    let sine = norm(lean);
    if !(sine > part::PARALLEL) { return None }
    // each's forms turned to the one along `n` (nought along the other's axis too), its length the
    // half width's inverse, and the one that parts the two
    let turned = |[f,g]: [V;2],along: V| {
        let (c,d) = (dot(f,along),dot(g,along));
        let e = c.dhypot(d);
        (1./norm(sub(scale(f,d/e),scale(g,c/e))),add(scale(f,c/e),scale(g,d/e)))
    };
    let ((h,l),(k,q)) = (turned(a,y),turned(b,z));
    let off = (h-k).abs()+(dot(sub(p,o),lean)/sine).abs();
    let within = if sine >= SHALLOW { tol.length() } else { tol.length()*sine };
    if !(off*wide.max(broad) <= within*h.min(k)) { return None }
    // each a plane's section of one of them: of the round one, where one is
    let on = if matches!(t,Surface::Cylinder(..)) { t } else { s };
    let sections = |n: V,at: f64| match on {
        Surface::Cylinder(c,r) => plane_cylinder(n,at,c,*r,tol),
        Surface::Affine(m) => {
            let Surface::Cylinder(c,r) = &m.of else { return vec![] };
            let back = form_through(&m.map,n);
            let len = norm(back);
            plane_cylinder(scale(back,1./len),(at-dot(n,m.map.t))/len,c,*r,Tol::new(tol.length()/m.stretch[1]))
                .iter().map(|c| c.mapped(&m.map).0).collect()
        }
        _ => vec![],
    };
    Some([1.,-1.].into_iter().flat_map(|sign| {
        let n = sub(l,scale(q,sign));
        let len = norm(n);
        sections(scale(n,1./len),(dot(l,o)-sign*dot(q,p))/len)
    }).collect())
}

/// An axis both surfaces may turn about: a surface of revolution's own (a sphere lends the other's),
/// or a plane's normal through the other's centre.
fn axis_of(s: &Surface,t: &Surface) -> Option<(V,V)> {
    match (s,t) {
        (Surface::Plane(_),_) | (Surface::Sphere(..),_) | (Surface::Affine(..),_) => None,
        _ => { let f = s.frame(); Some((f.o,f.z)) }
    }.or_else(|| match (s,t) {
        (Surface::Plane(p),Surface::Sphere(c,_)) => Some((c.o,p.z)),
        // (two about one centre turn about every line through it, any of them the axis: read about none,
        // a ball a hair less than its bore was searched for a meeting it has not, to the search's limit)
        (Surface::Sphere(c,_),Surface::Sphere(d,_)) => {
            let w = sub(d.o,c.o);
            Some((c.o,if norm(w) > 0. { unit(w) } else { c.z }))
        }
        (Surface::Sphere(c,_),Surface::Plane(p)) => Some((c.o,p.z)),
        _ => None,
    })
}

/// `m x = rhs` for a 3×3 system by Cramer's rule.
pub fn solve3(m: [V;3],rhs: V) -> V {
    let det = dot(m[0],cross(m[1],m[2]));
    let col = |k: usize| -> f64 {
        let mut a = m;
        for i in 0..3 { a[i][k] = rhs[i]; }
        dot(a[0],cross(a[1],a[2]))
    };
    [col(0)/det,col(1)/det,col(2)/det]
}

/// How far `p` stands off two surfaces at once: the larger of their signed distances' sizes.
fn off_both(a: &Surface,b: &Surface,p: V) -> f64 { a.implicit(p).abs().max(b.implicit(p).abs()) }

/// The sine of the angle two surfaces meet at, below which a trace is ill-conditioned (a point
/// within `tol` of both may be `tol / sin θ` off their meeting, and where they touch their meeting
/// has a singular point): refused, not traced (one degree).
pub(crate) const SHALLOW: f64 = 0.0175;

/// **Whether `p` and `q`, near each other and each on the three surfaces, are one point of theirs**: the
/// three turn the same way round at both. A line may cross a round wall twice however near, in and out: the
/// three turn opposite ways there, and the points are two. `None` where at either the three all but share a
/// tangent (`SHALLOW`), two of them nearly tangent among those: being on all three says little of where, then.
pub fn cross_once(three: [&Surface;3],p: V,q: V) -> Option<bool> {
    use crate::util::space::{cross,dot,normalised};
    let turn = |x: V| {
        let n = three.map(|s| normalised(s.gradient(x)));
        let t = dot(cross(n[0]?,n[1]?),n[2]?);
        (t.abs() >= SHALLOW).then_some(t > 0.)
    };
    Some(turn(p)? == turn(q)?)
}

/// The cosine within which a march runs the way a touch's branch does: `dot > BRANCH_LEAN`.
pub(crate) const BRANCH_LEAN: f64 = 0.9;

/// The cosine of the most a march's step turns through, about 5°: a step turning more is halved
/// (`trace_landing`, and `meeting::parametric`'s march in both surfaces' parameters).
pub(crate) const STEP_TURN: f64 = 0.996;

/// The cosine of a step turning little enough, under 2°, for the next to be half again as long.
pub(crate) const STEP_STRAIGHT: f64 = 0.9995;

/// **Where two surfaces touch at a point**: their meeting there, to second order. Over the plane
/// they share at `p`, `b`'s signed distance along `a` grows as `½ tᵀ Q t`, `Q` the difference of
/// their second fundamental forms (`a`'s turned by the sign of their normals' agreement): a
/// definite `Q` touches at `p` alone, an indefinite one meets in two branches crossing there along
/// its null directions. A touch: those directions (each either way; none for a definite `Q`), and
/// the radius within which the two stand nearer parallel than a trace can follow (`SHALLOW`), and
/// for a definite `Q` its least bend, signed as `b`'s distance grows (nought for an indefinite one).
/// `None` where `Q` is singular: the two touch along a curve through `p` (`touch_along`), or closer
/// than second order.
#[derive(Clone,Debug)]
pub(crate) struct Touch { pub at: V,pub branches: Vec<V>,pub radius: f64,pub bend: f64 }

/// The step two surfaces' derivatives are differenced over at `p`, a part of their finer feature
/// there: a cone's its radius of curvature at `p`, not at its frame's origin — nought where that is
/// the apex, whose differences were rounding alone, and many times too long nearer the apex than
/// the origin is.
fn difference_step(a: &Surface,b: &Surface,p: V) -> f64 {
    (DIFFERENCE_PART*a.feature_at(p).min(b.feature_at(p)).min(part::FEATURE_MOST)).max(DIFFERENCE_LEAST)
}

/// **Whether two surfaces touching at `p` touch along a curve through it** (#1170): their unit
/// normals' difference, whose rate along the way `e` of `p`'s tangent plane `touch` read as `least`
/// and along `w`, square to it, as `most`, grows by no more than a quarter of `least` out along `e`
/// both ways, `PROBE` steps of the differences — each point brought back across, along `w`, to where
/// the difference has nothing of `w` in it, as the curve bends or `e` leans off it. There `least` is
/// what the differences left of nought, and the null directions it gave `Q`, a few degrees either
/// side of `e`, no branches of the meeting: a march along one runs along the touch. Between two
/// surfaces that part to second order along `e` the rate read out along it is `least` and what the
/// next order adds to it one way, and takes from it the other.
fn touch_along(a: &Surface,b: &Surface,p: V,[e,w]: [V;2],[least,most]: [f64;2],h: f64) -> bool {
    let agree = if dot(a.gradient(p),b.gradient(p)) < 0. { -1. } else { 1. };
    let apart = |q: V| sub(unit(b.gradient(q)),scale(unit(a.gradient(q)),agree));
    let here = apart(p);
    let r = PROBE*h;
    [r,-r].into_iter().all(|r| {
        let (mut across,mut rate) = (0.,f64::INFINITY);
        for _ in 0..PROBE_SETTLES {
            let q = add(p,add(scale(e,r),scale(w,across)));
            let n = sub(apart(a.point(a.inverse(q))),here);
            rate = (dot(n,e)/r).abs();
            across -= dot(n,w)/most;
        }
        rate <= 0.25*least.abs()
    })
}

/// How many steps of the differences out `touch_along` probes.
const PROBE: f64 = 100.;

/// How many times `touch_along` brings a probe back across.
const PROBE_SETTLES: usize = 3;

pub(crate) fn touch(a: &Surface,b: &Surface,p: V) -> Option<Touch> {
    let (na,nb) = (unit(a.gradient(p)),unit(b.gradient(p)));
    let agree = if dot(na,nb) < 0. { -1. } else { 1. };
    let f = Frame::about(p,na);
    let (e1,e2) = (f.x,f.y);
    // each surface's second derivatives along the shared plane, by its exact gradient either side
    let h = difference_step(a,b,p);
    let hessian = |s: &Surface,t: V| scale(sub(s.gradient(add(p,scale(t,h))),s.gradient(sub(p,scale(t,h)))),0.5/h);
    let (ha1,ha2,hb1,hb2) = (hessian(a,e1),hessian(a,e2),hessian(b,e1),hessian(b,e2));
    let q11 = dot(e1,hb1)-agree*dot(e1,ha1);
    let q22 = dot(e2,hb2)-agree*dot(e2,ha2);
    let q12 = 0.5*(dot(e1,hb2)-agree*dot(e1,ha2)+dot(e2,hb1)-agree*dot(e2,ha1));
    let (mean,dev) = (0.5*(q11+q22),(0.25*(q11-q22)*(q11-q22)+q12*q12).sqrt());
    let (big,least) = (mean.abs()+dev,(mean.abs()-dev).abs());
    if !(least > part::FINE*big && big > 0.) { return None }
    // (asked where a branch would run the way of the least curvature, as near as a march is matched
    // to a branch: `tan² = least / big` between the two)
    if least < (1./(BRANCH_LEAN*BRANCH_LEAN)-1.)*big {
        // the principal ways of `Q`, the greater of `mean ± dev` along the first
        let (sn,cs) = (0.5*(2.*q12).datan2(q11-q22)).dsin_cos();
        let (first,second) = (add(scale(e1,cs),scale(e2,sn)),add(scale(e1,-sn),scale(e2,cs)));
        let (ways,rates) = if mean < 0. { ([first,second],[mean+dev,mean-dev]) } else { ([second,first],[mean-dev,mean+dev]) };
        if touch_along(a,b,p,ways,rates,h) { return None }
    }
    let radius = 2.*SHALLOW/least;
    let definite = q11*q22-q12*q12 > 0.;
    let bend = if definite { mean.signum()*least } else { 0. };
    // Q(ψ) = mean + B cos 2ψ + C sin 2ψ (B, C its deviation's parts), zero where they cancel
    let branches = if definite { Vec::new() } else {
        let phase = (2.*q12).datan2(q11-q22);
        let off = (-mean/dev).clamp(-1.,1.).dacos();
        [phase+off,phase-off].into_iter().flat_map(|w| {
            let (sn,cs) = (0.5*w).dsin_cos();
            let t = add(scale(e1,cs),scale(e2,sn));
            [t,scale(t,-1.)]
        }).collect()
    };
    Some(Touch {at:p,branches,radius,bend})
}

/// **Whether a definite touch holds alone over its radius** (#996 §3): `b`'s distance along `a`
/// grows from its own at the touch — some tolerances either way, where the two are found to touch —
/// the way `Q` turns it by at least half what `Q` gives it, `¼ λ ρ²` at `ρ` from the touch (`λ` its
/// least bend), on rings about it from its radius in to a two-hundred-fiftieth of it, each
/// a seventh of its radius from the next and its points as near — closer than that growth lets the
/// distance fall between them, which along `a` changes by no more than the sine of the angle the
/// two meet at, `λ ρ` to second order. So nothing within the radius, where the two stand nearer
/// parallel than a trace can follow and a search cannot part them, meets but the touch: what its
/// second order says is what its higher orders keep, however small the faces beside it. Its size
/// beside the faces is no part of it, and decides nothing (two cylinders crossed and touching, a
/// rim's round on a short edge and a wide blend whose foot it crosses, touched over 0.28 beside a
/// face 5.5 across). An indefinite touch, or one whose higher orders turn its distance within the
/// radius, is not shown to hold alone.
pub(crate) fn alone_over(a: &Surface,b: &Surface,t: &Touch) -> bool {
    if t.bend == 0. || !t.branches.is_empty() { return false }
    let f = Frame::about(t.at,unit(a.gradient(t.at)));
    let here = b.implicit(t.at);
    let (inner,mut rho) = (t.radius/256.,t.radius);
    while rho >= inner {
        for k in 0..48 {
            let (sn,cs) = (std::f64::consts::TAU*k as f64/48.).dsin_cos();
            let q = add(t.at,add(scale(f.x,rho*cs),scale(f.y,rho*sn)));
            let q = a.point(a.inverse(q));
            let r = distance(q,t.at);
            if !(t.bend.signum()*(b.implicit(q)-here) >= 0.25*t.bend.abs()*r*r) { return false }
        }
        rho *= 6./7.;
    }
    true
}

/// **The point near `p` where `a` and `b` touch**: on `a`, where `b`'s normal is `a`'s — the
/// critical point of `b`'s signed distance along `a` — by Newton over `a`'s tangent plane on the
/// difference of their unit normals, read from their exact gradients (its Jacobian, `Q`, by
/// differences of them); `None` where that does not settle, or settles off `b` (the two pass
/// apart or cross there, and do not touch).
///
/// **Settled by height, not by place** (#994): near a touch the slope is linear in the offset, so
/// Newton converges quadratically in it, but where the two curve nearly alike along one way (`Q`'s
/// least size `λ` small: a round of 1 resting on a blend of 20) the place is fixed along that way
/// only to the slope's rounding over `λ`, and a step bound of a fraction of `tol` is not one every
/// touch reaches. What the touch is for is the height `b` stands over `a` there, which a step `δ`
/// along the slope `g` changes by `½ |g · δ|`: settled once that is a thousandth of `tol`, or the
/// step itself is. **The height says so only where the two stand nearly parallel** (`SHALLOW`,
/// #717): along a branch of a saddle the step is square to the slope however far the touch is, and
/// a second step longer than half the first settled where the two cross at twenty-six degrees. (Two
/// sheets touching all but along a curve settle by it with a slope of a thousandth left, and steps
/// that no longer shrink.) The slope is read from both exact gradients, not from `b`'s signed distance by
/// differences, whose rounding it would carry over the step.
///
/// **But not while it still converges**: along a branch of the meeting through the touch the height
/// is nothing at every point, so a first step from a march along the branch rose nothing, though it
/// left the touch as far along the branch as Newton's square of the march's distance from it — the
/// two equal tori side by side, a plane's oval of their meeting ended 2e-4 along it from the point
/// the other curve through the touch ended at, two vertices, and the cut of each torus did not close.
/// A step under the height's bar ends it only where it shrank by less than half the one before.
///
/// **And none where it only crawls** (#717): towards a touch of a higher order than the second,
/// Newton goes a part of the way a step for ever, half or two thirds, the slope falling to a
/// quarter or a third each time, where towards one of the second order it soon falls away by its
/// square. `CRAWLS` such steps running, and there is no touch here `touch` can read: settled part of
/// the way there by height, for along a branch no step rises, a touch was read a thousandth of a
/// sheet off, with the branches its form has at that point and not at the touch.
///
/// **Sixteen steps** (#1013): where it settles on a touch it does in a dozen; past that it has
/// wandered off, steps of the surfaces' size, and settles if at all off both (the crossed tori's
/// sheets asked it a hundred times beside their folds, two of three running all thirty-two steps
/// to nothing, each step a dozen feet on two sheets).
pub(crate) fn touch_near(a: &Surface,b: &Surface,p: V,tol: Tol) -> Option<V> { touch_sought(a,b,p,tol).unwrap_or(None) }

/// The two surfaces touch near where a touch was sought to a higher order than the second: Newton
/// crawled towards it (`touch_near`), as far as the point.
pub(crate) struct Osculating(V);

/// `touch_near`, saying where it only crawled.
fn touch_sought(a: &Surface,b: &Surface,p: V,tol: Tol) -> Result<Option<V>,Osculating> {
    let on_a = |q: V| a.point(a.inverse(q));
    let mut x = on_a(p);
    let mut h = difference_step(a,b,x);
    let mut last = f64::INFINITY;
    let (mut last_slope,mut crawled,mut nearer) = (f64::INFINITY,0,false);
    for _ in 0..TOUCH_STEPS {
        let f = Frame::about(x,a.gradient(x));
        // b's unit normal less a's (turned to agree with it) at a point of a near x, along a's
        // tangent plane at x: nothing where the two are parallel
        let agree = dot(a.gradient(x),b.gradient(x)).signum();
        let slope = |s: f64,t: f64| {
            let q = on_a(add(x,add(scale(f.x,s),scale(f.y,t))));
            let n = sub(unit(b.gradient(q)),scale(unit(a.gradient(q)),agree));
            [dot(n,f.x),dot(n,f.y)]
        };
        let g = slope(0.,0.);
        let sine = g[0].dhypot(g[1]);
        crawled = if sine > CRAWL[0]*last_slope && sine < CRAWL[1]*last_slope { crawled+1 } else { 0 };
        // (**a touch beside a patch's edge crawls by its differences alone** (#1950): taken either side of
        // the edge, past which the patch runs on straight, they read half its bend. Once, they are taken
        // nearer, on one side; towards a touch of a higher order the steps crawl however near)
        if crawled >= CRAWLS {
            if nearer { return Err(Osculating(x)) }
            (nearer,crawled) = (true,1);
            h = (h*NEARER).max(part::ROUNDED.sqrt());
        }
        last_slope = sine;
        let ([sp,sm],[tp,tm]) = ([slope(h,0.),slope(-h,0.)],[slope(0.,h),slope(0.,-h)]);
        let j = [[(sp[0]-sm[0])/(2.*h),(tp[0]-tm[0])/(2.*h)],[(sp[1]-sm[1])/(2.*h),(tp[1]-tm[1])/(2.*h)]];
        let det = j[0][0]*j[1][1]-j[0][1]*j[1][0];
        if !(det.abs() > 0.) { return Ok(None) }
        let (ds,dt) = ((-g[0]*j[1][1]+g[1]*j[0][1])/det,(-g[1]*j[0][0]+g[0]*j[1][0])/det);
        x = on_a(add(x,add(scale(f.x,ds),scale(f.y,dt))));
        let (step,rise) = (ds.dhypot(dt),0.5*(g[0]*ds+g[1]*dt).abs());
        if !step.is_finite() { return Ok(None) }
        if step <= tol.root() || (rise <= tol.root() && sine <= SHALLOW && step > 0.5*last && crawled == 0) {
            return Ok((b.implicit(x).abs() <= tol.on_curve()).then_some(x))
        }
        last = step;
    }
    Ok(None)
}

/// What part of itself the slope falls to at each step of a Newton that crawls (`touch_near`):
/// `(1 − 1/m)^m` towards a slope vanishing to the order `m`, a quarter at 2 and under `1/e` at any,
/// with room either side.
const CRAWL: [f64;2] = [0.15,0.6];

/// How many such steps running say so.
const CRAWLS: usize = 4;

/// What part of their step the differences are taken at again, where a Newton crawls by them: near
/// enough to stand on one side of an edge it is a step of its own from.
const NEARER: f64 = 1./512.;

/// How many Newton steps `touch_near` takes before it gives a touch up.
const TOUCH_STEPS: usize = 16;

/// **A trace refused for two surfaces nearly touching where it marched** (`trace_beside`'s refusal
/// below `SHALLOW`): the surfaces' kinds, the angle they meet at there in degrees, and the point.
/// What a caller reads the meeting's ridges and its march in both surfaces' parameters for (#778 T4,
/// #942 F1, `meeting::marched`), known by its type and never by its words (#780 R3); said as before
/// where it stands. `osculating` where the two touch beside the point to a higher order than the
/// second, the branches of their meeting tangent there or crossing where no second order says how
/// (#717): what an arrangement that then fails to close names as why.
#[derive(Clone,Debug,PartialEq)]
pub struct Shallow { pub a: &'static str,pub b: &'static str,pub degrees: f64,pub at: V,pub osculating: bool }

impl Shallow {
    fn of(a: &Surface,b: &Surface,p: V,tol: Tol) -> Shallow {
        // (a double cone's tip is no touch, the slope there no function of the point: Newton goes
        // about one as it would towards a touch of a higher order)
        let tips = [tips_of(a),tips_of(b)];
        let osculating = [(a,b),(b,a)].into_iter().any(|(a,b)| touch_sought(a,b,p,tol).is_err_and(|Osculating(x)|
            !tips.iter().flatten().any(|t| distance(t.2,x) <= distance(x,p))));
        Shallow {osculating,a:a.kind(),b:b.kind(),degrees:norm(cross(a.gradient(p),b.gradient(p))).dasin().to_degrees(),at:p}
    }
}

impl std::fmt::Display for Shallow {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        let p = self.at;
        if self.osculating {
            return write!(f,"a {} and a {} touch beside [{:.4}, {:.4}, {:.4}] to a higher order than the second: their meeting is \
                ill-conditioned there, not built yet",self.a,self.b,p[0],p[1],p[2])
        }
        write!(f,"a {} and a {} meet at {:.2}° at [{:.4}, {:.4}, {:.4}], nearly touching: their meeting is ill-conditioned \
            there, not built yet",self.a,self.b,self.degrees,p[0],p[1],p[2])
    }
}

impl From<Shallow> for String { fn from(s: Shallow) -> String { s.to_string() } }

/// A shallow meeting, as the kernel's error: unproved (`Kind::Unproved`), its point the witness.
impl From<Shallow> for KernelError {
    fn from(s: Shallow) -> KernelError { KernelError::new(Kind::Unproved,s.to_string()).at(Witness::Point(s.at)).during("trace") }
}

/// The curves two surfaces meet in, traced through `seeds` (points on both) within the box
/// `[lo, hi]`: from each seed not already on a traced curve, a march along `∇a × ∇b` both ways
/// — each step predicted along the tangent and pulled onto both surfaces, shortened while the
/// tangent turns more than a few degrees — until it leaves the box or comes back to where it
/// began. A seed where the two are tangent (their normals parallel) is refused (`Shallow`), but
/// for one `beside` a meeting already known — about a point where the two touch and meet in nothing
/// on the faces asked of, or along an edge they touch along (`boolean`): there a seed traces
/// nothing and a march ends.
pub fn trace(a: &Surface,b: &Surface,seeds: &[V],lo: V,hi: V,tol: f64) -> Result<Vec<Curve>,Shallow> {
    trace_within(a,b,seeds,lo,hi,Tol::new(tol))
}

/// `trace` of a tolerance made (`Tol`): what the layer calls, its own in hand.
pub(crate) fn trace_within(a: &Surface,b: &Surface,seeds: &[V],lo: V,hi: V,tol: Tol) -> Result<Vec<Curve>,Shallow> {
    trace_beside(a,b,seeds,&mut |_| false,lo,hi,tol)
}

/// `trace`, ending where it comes `beside` a known meeting.
pub(crate) fn trace_beside(a: &Surface,b: &Surface,seeds: &[V],beside: &mut dyn FnMut(V) -> bool,lo: V,hi: V,tol: Tol)
    -> Result<Vec<Curve>,Shallow> {
    trace_landing(a,b,seeds,&mut Known {beside,land:&mut |_,_,_| None,held:&mut |_| None,end:&|_| None,interior:&[]},lo,hi,tol)
}

/// **Whether a march's step from `p` to `q`, going the way `t`, passes over spans of a sheet's net
/// in which the two surfaces come near parallel** (#717): a net's shape between two knots says
/// nothing of it past them, so a dip a few spans wide is seen from neither end of a step across
/// them all. Where a step passes a net's knot (one is enough: two surfaces touching along a curve
/// square to the march may do so on it), the way `∇a × ∇b` faces is read at each and in the middle
/// of each span, along the straight line in its parameters; turned about there, or fallen to under
/// half what it is at the step's ends, a shorter step is wanted. **The step a march leaves a touch
/// by** (`leaving`) starts where the two are parallel, with no rate read yet to say where they
/// would be again, so it is read whatever it passes, a net's one span at its middle; so is one from
/// a touch found ahead back to where the march stands (`nearer`).
fn detail_passed(a: &Surface,b: &Surface,p: V,q: V,t: V,leaving: bool) -> bool {
    [(a,b),(b,a)].into_iter().any(|(s,o)| {
        let Surface::BSpline(_,n) = s else { return false };
        // (a net with no knot within has none to pass)
        let d = n.domain();
        if !leaving && (0..2).all(|k| n.breaks(k,d[k]).is_empty()) { return false }
        let [x,y] = crate::util::warm::kept(|| [s.inverse(p),s.inverse(q)]);
        let mut at: Vec<f64> = (0..2).flat_map(|k| n.breaks(k,[x[k],y[k]]).into_iter().map(move |c| (c-x[k])/(y[k]-x[k]))).collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|x,y| (*x-*y).abs() < part::PARAM_SLACK);
        if at.is_empty() && !leaving { return false }
        let way = |f: f64| {
            let uv = std::array::from_fn(|k| x[k]+f*(y[k]-x[k]));
            let on = s.point(uv);
            s.normal(uv).zip(crate::util::space::normalised(crate::util::warm::kept(|| o.gradient(on)))).map(|(m,n)| dot(cross(m,n),t))
        };
        let (Some(first),Some(last)) = (way(0.),way(1.)) else { return false };
        let least = 0.5*first.abs().min(last.abs());
        // (the way it faces read from the end it is longer at: a march leaving a touch starts at nought)
        let facing = if first.abs() > last.abs() { first } else { last }.signum();
        let spans = [&[0.],&at[..],&[1.]].concat();
        let middles: Vec<f64> = spans.windows(2).map(|w| 0.5*(w[0]+w[1])).collect();
        at.into_iter().chain(middles).any(|f| way(f).is_some_and(|w| w*facing < least))
    })
}

/// **What a trace is told of the meetings known already**: whether a point is beside one, where a
/// seed traces nothing and a march ends, and how a march ended there is carried on to it — given the
/// last point it landed, the points of the meeting from there to where it joins the known one (#880
/// Q1b: a branch arriving at a touch along an edge, where the two surfaces part too slowly for a step
/// to land, joins the edge where they pass through each other); `None` where it is not. Where a touch
/// stands on an edge both surfaces hold and cross along, the point of that edge (`held`, #1933);
/// `None` where it stands on none. Which touch is an edge's own end, that edge crossing the other
/// surface beside it nowhere told apart from it (`end`, #1950). And which of its seeds stand inside a
/// face, where a search laid them and no edge crosses: no vertices, so none a touch is held at (#716).
pub(crate) struct Known<'k> { pub beside: &'k mut dyn FnMut(V) -> bool,pub land: &'k mut dyn FnMut(V,V,bool) -> Option<Vec<V>>,
    pub held: &'k mut dyn FnMut(&Touch) -> Option<V>,pub end: &'k dyn Fn(V) -> Option<V>,pub interior: &'k [V] }

/// `trace_beside`, a march that ends beside a known meeting carried on to it where `known.land` says
/// how.
pub(crate) fn trace_landing(a: &Surface,b: &Surface,seeds: &[V],known: &mut Known,lo: V,hi: V,tol: Tol) -> Result<Vec<Curve>,Shallow> {
    let Known {beside,land,held,end,interior} = known;
    use super::geom::Traced;
    let across = |p: V| cross(a.gradient(p),b.gradient(p));
    let along = |t: V| { let n = norm(t); (n > SHALLOW).then(|| scale(t,1./n)) };
    let tangent = |p: V| -> Option<V> { along(across(p)) };
    let shallow = |p: V| Shallow::of(a,b,p,tol);
    use crate::meeting::continuation::{advance,Landing};
    use crate::util::context::{self,Count};
    let certify = match context::continuation_override() {
        Some(enable) => enable && (a.sheet() || b.sheet()),
        None => crate::meeting::continuation::automatic(a,b),
    };
    let probe = Traced::new(a.clone(),b.clone(),vec![],false);
    let diag = norm(sub(hi,lo)).max(tol.length());
    let h0 = (a.feature_within(lo,hi).min(b.feature_within(lo,hi))/12.).min(diag/24.).max(diag*LEAST_STEP);
    let inside = |p: V,pad: f64| (0..3).all(|k| p[k] >= lo[k]-pad && p[k] <= hi[k]+pad);
    let mut curves: Vec<Curve> = Vec::new();
    // the seeds projected onto both, once; those landing on both are where a patch's edge crosses
    // the other
    let projected: Vec<V> = seeds.iter().map(|&s| probe.project(s)).collect();
    let edge_seeds: Vec<V> = projected.iter().copied()
        .filter(|&q| off_both(a,b,q) <= tol.flat()).collect();
    // those of them a face's edge gave, each a vertex of the solids
    let vertices: Vec<V> = seeds.iter().zip(&projected)
        .filter(|&(s,&q)| !interior.contains(s) && off_both(a,b,q) <= tol.flat()).map(|(_,&q)| q).collect();
    // the curves traced so far, as traced (exact: each point a projection onto both surfaces), so a
    // seed on one is known by its distance to the curve and not to a polyline's chords
    let mut traced_so_far: Vec<Curve> = Vec::new();
    // **a meeting through a point where the two touch** (#218's 1, #58): two rounds tangent to
    // one face meet in a curve that ends where both touch it — a point where the two surfaces
    // touch and their meeting has two branches crossing (`touch`). A march arriving there ends
    // there; a seed standing there is traced from once the rest are, along each half of each
    // branch no curve has arrived along
    // (found walking over either: a fitted sheet's foot is read numerically, an analytic one's not)
    // **a touch is held at a vertex it cannot be told from** (#1161): a seed where a face's edge
    // crosses the other, within the reach at which a point on both is read as on their meeting at the
    // angle they meet at there (`Tol::on_meeting`), is the touch, whose place along the way the two
    // curve nearly alike is fixed only to the slope's rounding (`touch_near`); and the vertex is where
    // the faces' edges end. Found 4e-6 along it (a round of 0.6 on a stern where the top edge of a
    // round of 1 is tangent to the stern too), the curve leaving the touch passed beside its vertex,
    // and the face's cut did not close. A seed a search laid inside a face is no vertex and holds
    // none (#716): a fitted vault's grid had one 2.4e-4 off the crown, which moved there
    let sine = |x: V| norm(cross(unit(a.gradient(x)),unit(b.gradient(x))));
    // (**and over the surface whose edge it is, where it is a hair past that edge** (#1972): over the
    // other, which runs on, it settles past the edge by height alone, where the surface runs on straight
    // and no second order reads the two. Held to the edge, it is read. Only there: two sheets one but for
    // a rounding read no touch over the first, and over the second would read one in that rounding)
    let touch_at = |q: V| -> Option<Touch> {
        let at = touch_near(a,b,q,tol).or_else(|| touch_near(b,a,q,tol))?;
        let (at,mut t) = match touch(a,b,at) {
            Some(t) => (at,t),
            None if b.off_patch(at).is_some_and(|d| d > tol.on_curve()) => {
                let at = touch_near(b,a,q,tol)?;
                (at,touch(a,b,at)?)
            }
            None => return None,
        };
        if distance(at,q) > 2.*t.radius.max(h0) { return None }
        let vertex = vertices.iter().copied().filter(|&s| distance(s,at) <= tol.on_meeting(sine(s)))
            .min_by(|x,y| distance(*x,at).total_cmp(&distance(*y,at)));
        if let Some(s) = vertex.or_else(|| end(at)) { t.at = s }
        Some(t)
    };
    // whether a touch has a branch the way `t` a march runs
    let aligned = |u: &Touch,t: V| u.branches.iter().any(|&d| dot(d,t) > BRANCH_LEAN);
    // whether a touch found ahead of `p` has another nearer than it (#717): the search settles on
    // whichever of the two it falls to, and the march ended at the farther would run through the other
    let nearer = |p: V,t: V,u: &Touch| detail_passed(a,b,u.at,p,t,true);
    // **the corners the meeting turns on a sheet's crease** (#1280, `creased::corners`), known before
    // any march and each a point its curves end at, as they do at a touch; one a face's edge crosses
    // at held at that vertex
    let mut corners = crate::creased::corners(a,b,lo,hi,tol);
    for x in &mut corners {
        if let Some(&s) = vertices.iter().find(|&&s| distance(s,x.at) <= tol.on_curve()) { x.at = s }
    }
    let mut touches: Vec<Touch> = corners.clone();
    // the vertices standing beside a known meeting the two may touch at: a curve ends at such a
    // touch, none is traced from it (its other branches run along that meeting)
    let mut beside_known: Vec<V> = Vec::new();
    // the seeds, then each touch's half-branches: a start, and the sense its march leaves in (none:
    // both ways from a seed)
    let mut starts: Vec<(V,Option<V>)> = projected.iter().map(|&p| (p,None)).collect();
    let tips = [tips_of(a),tips_of(b)];
    let apices = apices_held(a,b,&tips,tol);
    let (mut k,mut left) = (0,0);
    loop {
        // every start traced: each touch's half-branches no curve arrived along, once a touch — a
        // touch a half-branch of another first arrived at among them (#716)
        while k == starts.len() && left < touches.len() {
            queue_branches(&mut starts,&touches[left],&traced_so_far,tol);
            left += 1;
        }
        let Some(&(p0,leaving)) = starts.get(k) else { break };
        k += 1;
        if leaving.is_none() && traced_so_far.iter().any(|c| crate::util::space::distance(c.point(c.inverse(p0)),p0) <= tol.on_curve()) { continue }
        // a seed that is a corner, whose legs are traced from it once the rest are
        if leaving.is_none() && crate::creased::is_corner(&corners,a,b,p0,sine(p0),tol) { continue }
        // a cone's apex the other touches there alone: nothing to trace from it
        if leaving.is_none() && apex_alone(a,b,&tips,p0,tol) { continue }
        // **a seed where the two stand all but tangent beside a touch known along a curve, on the
        // branch that crosses it** (#1183): the branch from it down to that crossing, and the way out
        // of it the other way, marched as a half-branch of a touch is
        let mut down: Option<(Vec<V>,V)> = None;
        if leaving.is_none() && tangent(p0).is_none() {
            if beside(p0) {
                // (a vertex the two touch at, beside a known meeting: where a curve ends, `at_vertices`)
                if vertices.contains(&p0) && !beside_known.contains(&p0) { beside_known.push(p0) }
                continue
            }
            let way = cross(a.gradient(p0),b.gradient(p0));
            if norm(way) > part::NOUGHT {
                let way = unit(way);
                down = [1.,-1.].into_iter().find_map(|s| land(p0,scale(way,s),false).map(|to| (to,scale(way,-s))));
            }
            if down.is_none() { match touch_at(p0) {
                // where the two touch at that point alone (their meeting there no curve, `touch`'s
                // `Q` definite): nothing to trace from it
                Some(t) if t.branches.is_empty() => continue,
                Some(t) => {
                    if !touches.iter().any(|u| distance(u.at,t.at) <= tol.on_curve()) { touches.push(t); }
                    continue
                }
                // no touch at a point: the two touch along a curve through it, read from the
                // meeting's critical set by whoever asked (`meeting::ridges_from`, #778)
                None => return Err(shallow(p0)),
            } }
        }
        // (walked out along `∇a × ∇b`, however short, by steps of the nearer radius there, to where
        // the march can take it on or off the faces)
        let (mut walked,mut p0,mut leaving) = (Vec::new(),p0,leaving);
        if let Some((_,away)) = down {
            let (mut p,mut t) = (p0,away);
            let mut h = a.feature_at(p).min(b.feature_at(p)).min(diag)/96.;
            for _ in 0..WALKED_MOST {
                if tangent(p).is_some() { break }
                let q = probe.project(add(p,scale(t,h)));
                let way = cross(a.gradient(q),b.gradient(q));
                let turned = dot(way,t)/norm(way).max(part::NOUGHT);
                if !(off_both(a,b,q) <= tol.flat() && turned.abs() >= STEP_TURN) {
                    if h <= h0*SHORTEST { return Err(shallow(p)) }
                    h *= 0.5;
                    continue
                }
                walked.push(p);
                (p,t) = (q,scale(way,turned.signum()/norm(way)));
                if !inside(p,0.) { break }
            }
            if tangent(p).is_none() && inside(p,0.) { return Err(shallow(p)) }
            (p0,leaving) = (p,Some(t));
        }
        let mut halves: Vec<Vec<V>> = Vec::new();
        let mut closed = false;
        // (a march from a cone's apex round a loop back to it: the meeting, its ends one point)
        let mut round = false;
        // a point on both surfaces and on both patches: past a sheet's domain its foot is held at the
        // edge and its signed distance runs on along its tangent extension, so it is the distance to
        // the patch itself that says so — read by the signed one alone, a trace went back and forth at
        // an edge a hundred thousand times
        let lands = |q: V| {
            let off = |s: &Surface| s.off_patch(q).unwrap_or(0.);
            off_both(a,b,q).max(off(a)).max(off(b)) <= tol.flat()
        };
        // whether a sheet's normal turns about between two points: across its fold, or onto another
        // layer of it
        let turned_about = |p: V,q: V| [a,b].iter().any(|s| s.sheet() && dot(s.gradient(p),s.gradient(q)) < 0.);
        // **a step is projected on the layer the march stands on**: beside a sheet's fold a step's
        // end, off the sheet by the curve's sag, stands nearer the layer behind it, and projected
        // there the march ended as at the fold, up to a step short of it and of the vertex beyond.
        // So where the normal turns about, the step is projected again from the feet of the point
        // it leaves, and that taken where it lands and its normal does not
        // (the surfaces' searches left with their warm starts as the projection leaves them)
        let on_its_layer = |p: V,x: V,h: f64| {
            let q = probe.project(x);
            crate::util::warm::kept(|| {
                if !turned_about(p,q) { return q }
                let on = probe.projected(x,[a,b].map(|s| s.sheet().then(|| s.inverse(p)))).0;
                if lands(on) && distance(p,on) <= 1.5*h+tol.flat() && !turned_about(p,on) { on } else { q }
            })
        };
        for sense in [1.,-1.] {
            // from a touch, one way only: out along its half-branch
            if leaving.is_some() && sense < 0. {
                // (back the way it was walked out, and down to the crossing)
                halves.push(std::iter::once(p0).chain(walked.drain(..).rev()).chain(down.take().into_iter().flat_map(|x| x.0)).collect());
                continue
            }
            let mut pts = vec![p0];
            let mut p = p0;
            // (a seed where the two touch has no tangent to march along: refused as nearly touching)
            let mut t = match leaving { Some(d) => d,None => match tangent(p0) { Some(t) => scale(t,sense),None => return Err(shallow(p0)) } };
            let mut h = h0;
            // a march from a touch steps out along its branch before it reads the meeting's tangent
            if leaving.is_some() {
                let mut r = crate::creased::first_step(&corners,p0,h0,tol);
                let mut first = loop {
                    let q = probe.project(add(p0,scale(t,r)));
                    if tangent(q).is_some() || r > 64.*h0 || !lands(q) || !inside(q,h0) { break q }
                    r *= 2.;
                };
                // (and no farther than a sheet's detail lets it see: a second touch nearer than that
                // step was passed over, #717; as far as it has a tangent to march by)
                while r > h0*SHORTEST && lands(first) && inside(first,h0) && detail_passed(a,b,p0,first,t,true) {
                    r /= 2.;
                    let q = probe.project(add(p0,scale(t,r)));
                    if tangent(q).is_none() || !lands(q) { break }
                    first = q;
                }
                // **a half-branch that leaves the faces while the two still touch along it**
                // (#1161): traced only as far as the faces, off a patch (a sheet run on past its
                // edge) or out of the box — the piece up to the patch's edge, where the edge is that
                // far on, and else nothing. Two rounds of one radius on one floor, each run on into
                // the floor past its foot, touch where their feet cross, and two of the touch's
                // half-branches run the other way, into the run-on: past both feet the two are one
                // plane, past one a round on its own foot. Stepped out there to sixty-four steps, the
                // trace refused the whole meeting (benchy's well, its aft round on its side round,
                // read 9 mm off in the floor), the corner's one curve with it; or met where a run-on
                // parts from the round it touches at last, and took that point 3 mm off for the
                // curve's second (a round of 0.6 on the stern, touching there the top edge of the aft
                // round, cut by a chord across both). A blend narrower than a step about the touch
                // (a band's corner shrunk) holds a piece of each half-branch, kept where its edge
                // stands farther from the touch than the two can be told apart at (`on_meeting`)
                if !lands(first) || !inside(first,h0) {
                    let along = |m: f64| probe.project(add(p0,scale(t,m)));
                    let kept = |m: f64| { let q = along(m); lands(q) && inside(q,0.) };
                    let r = distance(first,p0);
                    let (m,_) = crate::util::roots::bisect(0.,r,|x,y| 0.5*(x+y),|x,y| y-x > tol.length(),kept);
                    // (the edge's own crossing there, a vertex, where the end cannot be told from it, as
                    // a march leaving a patch ends at: left the patch's slack past it, the end was
                    // taken for the touch's own again, #1950)
                    let end = along(m);
                    let end = vertices.iter().copied().filter(|&s| distance(s,end) <= tol.on_meeting(sine(end)).min(0.5*distance(s,p0)))
                        .min_by(|x,y| distance(*x,end).total_cmp(&distance(*y,end))).unwrap_or(end);
                    if m > 0. && distance(end,p0) > tol.on_meeting(sine(end)) { pts.push(end) }
                    halves.push(pts);
                    continue
                }
                let Some(tq) = tangent(first) else { return Err(shallow(first)) };
                pts.push(first);
                p = first;
                t = if dot(tq,t) < 0. { scale(tq,-1.) } else { tq };
            }
            // the way `∇a × ∇b` faces the march: it turns about only through a point where the two
            // are parallel, a touch a step may cross without landing where they nearly are
            let here = across(p);
            let mut facing = dot(here,t) > 0.;
            // **no step longer than the way to where the two would be parallel** (#717): the sine
            // they meet at, and its rate along the march, say how far on it would vanish. A step past
            // that may have run across a touch whose branches are tangent there, where `∇a × ∇b`
            // comes to nothing and does not turn, or across two, where it turns twice; one as long
            // arrives at the first. (The rate by a difference at the point, taken at the first step
            // and wherever the last one's shows the sine falling; the steeper of the two)
            let mut sine_here = norm(here);
            let rate_at = |p: V,t: V,sine: f64| { let d = difference_step(a,b,p); (norm(across(add(p,scale(t,d))))-sine)/d };
            let mut rate = if leaving.is_some() { 0. } else { rate_at(p,t,sine_here) };
            // how many steps running have landed back where they stood (`stalled` below), and the
            // path's boxes, each over 32 of its steps (`on_path`)
            let mut prior: Option<Landing> = None;
            let mut stalled = 0;
            let mut boxes: Vec<(V,V)> = Vec::new();
            // whether it marches on to a patch's edge past where the two stand all but parallel
            // (`past_edge` below)
            let mut shallowly = false;
            for _ in 0..100_000 {
                // each step counted against the build's budget (#777 V3): a stopped build ends here
                if !crate::util::meter::charge(crate::util::meter::Stage::Trace,1,|| (p,format!("{} × {}",a.kind(),b.kind()))) { break }
                if sine_here+rate*h < 0. { h = (-sine_here/rate).max(h0*SHORTEST) }
                // (up to a vertex ahead by halves of the way, the vertex its end where its heading passes
                // it: another branch's vertex stands off to one side however near the march comes)
                if let Some(x) = shallowly.then(|| vertex_ahead(&vertices,p,t,h,tol)).flatten() {
                    let on = dot(sub(x,p),t);
                    if distance(x,add(p,scale(t,on))) <= tol.on_curve() {
                        drop_crowding(&mut pts,x,0.25*h0,tol);
                        pts.push(x);
                        break
                    }
                    h = (0.5*on).max(h0*SHORTEST);
                }
                // Keep the pivot and root enclosure until the trace needs
                // an ordinary projection. Discard a rejected trial entirely.
                // Lengths above h0 are speculative and require a certified
                // handoff. Each retry re-enters the metered loop at the
                // same p, with the same prior and the next shorter length.
                let longer = h > h0;
                let step = if certify {
                    context::count(Count::ContinuationAttempts,1);
                    if longer { context::count(Count::LongerTrials,1) }
                    let uv = prior.map(|v| v.uv).unwrap_or_else(|| crate::util::warm::kept(|| {
                        let ([u,v],[w,z]) = (a.inverse(p),b.inverse(p));
                        [u,v,w,z]
                    }));
                    advance(a,b,uv,p,t,h,tol.length(),prior.as_ref()).filter(|v| {
                        let d = dot(sub(v.point,p),t);
                        d >= 0.5*h && distance(v.point,p) <= 1.5*h
                    })
                } else { None };
                let q = match step {
                    Some(v) => v.point,
                    None if longer => { h *= 0.5; continue }
                    None => {
                        if certify { context::count(Count::ProjectionSteps,1) }
                        on_its_layer(p,add(p,scale(t,h)),h)
                    }
                };
                // **one arriving at a corner on a sheet's crease ends there** (#1280): past it the other
                // side's slope, and another leg of the meeting
                if let Some(x) = crate::creased::ahead(&corners,p,t,h,pts.len() > 1,&|q| probe.project(q),tol) {
                    drop_crowding(&mut pts,x,0.25*h0,tol);
                    if distance(x,*pts.last().unwrap()) <= tol.length() && pts.len() > 1 { pts.pop(); }
                    pts.push(x);
                    break
                }
                // **a march arriving at a cone's apex the other surface holds ends there** (a spindle
                // torus's pole is one, its lemon's tip): the cone is singular at its apex and the
                // meeting crosses itself there, a branch from either nappe running on through it, so a
                // step across it lands on whichever branch the projection takes — the cylinder along
                // whose wall a cone stands from rim to rim, its apex on the top rim, had its march up one branch come back down the other, the
                // curve fitted through that hook and inverted onto the cone's far side at the apex
                // — and where the march began at that apex, it went round a loop from the apex back
                // to it, which is the meeting whole, the other way round it the same loop (a cone
                // stood inside a rod, its axis along the rod's and its apex on the rod's wall)
                if let Some(x) = apex_ahead(&apices,p,t,h,tol) {
                    drop_crowding(&mut pts,x,0.25*h0,tol);
                    if distance(x,*pts.last().unwrap()) > tol.length() { pts.push(x) }
                    round = pts.len() > 3 && distance(x,p0) <= tol.length();
                    break
                }
                // a projection that does not reach both surfaces (`lands`): a step too long
                // (shortened), or past a sheet's domain (still so at the least step), the end of this
                // direction
                if step.is_none() && !lands(q) {
                    // a step too long for the projection to land: shorter, as a turn too sharp is
                    if h > h0*SHORTEST { h /= 2.; continue }
                    if super::debug() {
                        // (asked of the surfaces' searches with their warm starts kept as they were)
                        let off = crate::util::warm::kept(|| (a.implicit(q),b.implicit(q)));
                        eprintln!("brep:   a step left the surfaces after {} points: {:.1e} and {:.1e} off, h {h:.1e}",pts.len(),off.0,off.1);
                    }
                    // **a trace leaving a patch ends on its edge**: a march standing on an edge
                    // crossing already (seeded there) ends there; else the last step's length is
                    // halved between where it lands on the patch and where it does not, so the end is
                    // the edge's crossing (a vertex the curve's edge ends at), not up to a step short
                    // of it — and where an edge crossing it was seeded from lies within that step
                    // ahead, that vertex, which a sheet's numerical foot finds only to its slack
                    if edge_seeds.iter().any(|&s| distance(s,p) <= tol.length()) { break }
                    let along = |m: f64| probe.project(add(p,scale(t,m)));
                    let (inside_h,_) = crate::util::roots::bisect(0.,h,|x,y| 0.5*(x+y),|x,y| y-x > tol.length(),|m| lands(along(m)));
                    let last = (inside_h > 0.).then(|| along(inside_h));
                    let end = last.unwrap_or(p);
                    let crossing = edge_seeds.iter().copied()
                        .filter(|&s| dot(sub(s,p),t) > 0. && distance(s,end) <= (h+tol.flat()).min(distance(s,p)+tol.length()))
                        .min_by(|x,y| distance(*x,end).total_cmp(&distance(*y,end)));
                    if let Some(q) = crossing.or(last) {
                        drop_crowding(&mut pts,q,0.25*h0,tol);
                        if distance(q,*pts.last().unwrap()) > tol.length() { pts.push(q) }
                    }
                    break
                }
                // Near a fold, projecting a short predictor can land on a
                // different layer of a sheet. Both residuals can vanish
                // there, even when both halves now follow the same arc.
                // Bound the advance as in the parametric march, allowing
                // for the same landing slack as the residual check.
                if (a.sheet() || b.sheet()) && distance(p,q) > 1.5*h+tol.flat() {
                    if h > h0*SHORTEST { h /= 2.; continue }
                    if super::debug() { eprintln!("brep:   a step jumped off a sheet at {p:?} to {q:?}, h {h:.1e}") }
                    if let Some(x) = vertex_ahead(&edge_seeds,p,t,h0,tol) {
                        drop_crowding(&mut pts,x,0.25*h0,tol);
                        pts.push(x);
                    }
                    break
                }
                let there = across(q);
                // **the touch ahead past a patch's edge is not where the meeting ends on that patch**
                // (#1950): it ends where it crosses the edge, a vertex ahead. The touch, sought over the
                // patch, is held at the edge's nearest place to it, and the march ended there: on a wall
                // swept from the foot of a boss leaning a hair off square to it, 0.008 along the wall's
                // edge from where the meeting crosses it, and the wall beside had no cut to join. So
                // the march goes on, however nearly parallel the two, by `∇a × ∇b` as it stands
                let past_edge = || crate::util::warm::kept(|| {
                    let ahead = |x: V,from: V| dot(sub(x,from),t) > 0.7*distance(x,from);
                    let Some(u) = touch_at(q).filter(|u| aligned(u,t) && ahead(u.at,p)) else { return false };
                    // (held there and no touch: the two are parallel at one on the edge itself, and short
                    // of one past it they meet at the sine that far off it makes of the sine here)
                    let left = (sine(u.at)/sine(p)).min(0.5);
                    if distance(p,u.at)*left/(1.-left) <= tol.on_curve() { return false }
                    let on = add(u.at,scale(t,tol.near()));
                    [a,b].iter().any(|s| s.off_patch(on).is_some_and(|off| off > 0.5*tol.near()))
                        && vertices.iter().any(|&s| ahead(s,p) && distance(s,u.at) > tol.on_curve()
                            && distance(s,u.at) < distance(p,u.at))
                });
                shallowly = shallowly || along(there).is_none() && !longer && past_edge();
                let way = if shallowly && norm(there) > part::NOUGHT { Some(unit(there)) } else { along(there) };
                let Some(tq) = way else {
                    if longer { h *= 0.5; continue }
                    // into a known meeting: what runs on from there is known, or off the faces.
                    // **But a step that ran across a touch ends at the touch** (#879): a touch on a
                    // face's own edge — a round tangent to the face a second round is tangent to,
                    // the two rounds' meeting ending where both touch it — has the far side of its
                    // crossing off that face, so a step landing there is beside a meeting known
                    // (`outside`), and the march ended a step past the vertex its curve ends at. The
                    // curve then ran through that vertex and, traced the other way round as well,
                    // through it twice: an edge laid along it took one passage and left the span
                    // from the other unlaid, two cells of the arrangement joined across it
                    // **a branch arriving at a touch along a known edge joins that edge** (#880 Q1b):
                    // where the two part too slowly for a step to land, carried on from the last point
                    // of the meeting to where it leaves the touch (`land`), a point of the edge, and no
                    // touch there read as a point of its own (whose other half-branches, run along the
                    // touch, were traced as curves beside the edge)
                    if let Some(more) = { let near = beside(q); land(p,t,near) } {
                        for x in more { if distance(x,*pts.last().unwrap()) > tol.length() { pts.push(x) } }
                        break
                    }
                    let touched = touch_at(q).filter(|u| aligned(u,t));
                    let crossed = touched.as_ref().is_some_and(|u| dot(sub(q,u.at),t) > 0.);
                    if beside(q) && !crossed {
                        // **a touch ahead on an edge the two cross along is where the march ends** (#1933):
                        // there the meeting's other branch crosses that edge, and beside it the two stand
                        // as near parallel as beside one they touch along, so a step landing short of the
                        // touch read as beside a known meeting. Of the four marches arriving, one was
                        // ended at the touch only where its last step chanced to cross it, and where none
                        // did, a boss leaning square across a block's edge had its wall left uncut
                        let ahead = touched.filter(|u| dot(sub(u.at,p),t) > 0.);
                        if let Some((u,at)) = ahead.and_then(|u| held(&u).map(|at| (u,at))) {
                            end_at_touch(&mut pts,&mut touches,Touch {at,..u},h0,tol);
                        } else { pts.push(q) }
                        break
                    }
                    // **onto a vertex on a sheet's fold** (#1041): the sheet has no normal there to
                    // read a tangent by, and the two, standing farther apart a step before than two
                    // parallel within it may (`STEP_TURN`, as below), do not touch there
                    let fold = [a,b].iter().any(|s| s.sheet()) && sine_here > (1.-STEP_TURN*STEP_TURN).sqrt();
                    let vertex = edge_seeds.iter().copied().find(|&s| distance(s,q) <= tol.length());
                    if let (None,true,Some(x)) = (&touched,fold,vertex) {
                        drop_crowding(&mut pts,x,0.25*h0,tol);
                        pts.push(x);
                        break
                    }
                    // into a point where the two touch, along one of its branches: ending there
                    let Some(touched) = touched else { return Err(shallow(q)) };
                    if h > h0*SHORTEST && nearer(p,t,&touched) { h /= 2.; continue }
                    end_at_touch(&mut pts,&mut touches,touched,h0,tol);
                    break
                };
                // **a march across a sheet's fold has ended** (#1013): a surface's normal turns
                // through no more than a step's few degrees along a regular march, so one that turns
                // about between `p` and `q` has crossed where a sheet's net folds back on itself, its
                // parameters' rates parallel; past it the meeting runs on the net's other layer,
                // which no face on one layer holds. Carried on, the crossed tori's meeting beside a
                // fold of B's sheet turned back along itself, looped and was fitted through its loop
                // 7e-4 off both sheets. It ends at its last point before the fold — **or at the
                // vertex an edge crosses there** (#1041): where a crossing seeded from lies a step
                // ahead, the fold is the sheet's own edge (a sweep's cuspidal rail), and the march
                // comes on to it by shorter steps and ends at it. Ended up to a step short, it left
                // the vertex to a stub of its own, and the hypoid gear's trim, its fan's wall open
                // along the blank's cylinder, was refused and made twice over
                if turned_about(p,q) {
                    if longer { h *= 0.5; continue }
                    let vertex = vertex_ahead(&edge_seeds,p,t,h0,tol);
                    if vertex.is_some_and(|x| distance(x,p) > 0.25*h0) && h > h0*SHORTEST { h /= 2.; continue }
                    if super::debug() { eprintln!("brep:   a march crossed a sheet's fold after {} points at {p:?}",pts.len()) }
                    if let Some(x) = vertex {
                        drop_crowding(&mut pts,x,0.25*h0,tol);
                        pts.push(x);
                    }
                    break
                }
                let turned = (dot(tq,t) > 0.) != facing;
                let tq = if dot(tq,t) < 0. { scale(tq,-1.) } else { tq };
                let cosine = dot(tq,t);
                if (longer && turned) || (cosine < STEP_TURN && h > h0*SHORTEST) { h /= 2.; continue }
                // **nor over a sheet's detail finer than itself** (#717, `detail_passed`): two touches
                // within a step whose ends the surfaces meet level at leave no trace at either
                if step.is_none() && !turned && h > h0*SHORTEST && detail_passed(a,b,p,q,t,false) { h /= 2.; continue }
                // **a step across a touch** (two vaults' groins crossing at their crown, where the
                // two are tangent): `∇a × ∇b` turned about between its ends, so it vanished between
                // them, where it shrinks to nothing; a touch there along this march's branch ends the
                // march, as one arrived at does, so the meeting's curves end at the touch, a vertex
                // its four half-branches share, and do not run through it as one curve
                if turned {
                    let sine = |x: V| norm(cross(a.gradient(x),b.gradient(x)));
                    let (sp,sq) = (sine(p),sine(q));
                    let middle = add(p,scale(sub(q,p),sp/(sp+sq)));
                    let crossed = touch_at(middle).filter(|u| distance(u.at,middle) <= h && aligned(u,t));
                    if h > h0*SHORTEST && crossed.as_ref().is_some_and(|u| nearer(p,t,u)) { h /= 2.; continue }
                    if let Some(touched) = crossed { end_at_touch(&mut pts,&mut touches,touched,h0,tol); break }
                    // **turned, and no touch read there** (#717): a touch of a higher order, or along
                    // a curve. Shorter, a step lands where the two stand nearly parallel and is read
                    // there; turned still at the least step, the meeting is refused, not run through.
                    // But beside a double cone's tip a gradient turns about with no touch, and the
                    // march goes on; **as it does where the two stand well apart at the least step**:
                    // over one so short a normal turns through less than a whole step's turn
                    // (`STEP_TURN`), so two parallel within it meet at no more than that at its ends.
                    // The crossed tori's sheets turn about at their creases meeting at 40° to 90°,
                    // and refused there, their cut's mesh was left open
                    if !tips.iter().flatten().any(|c| distance(c.2,middle) <= h) {
                        if h > h0*SHORTEST { h /= 2.; continue }
                        if sp.max(sq) <= (1.-STEP_TURN*STEP_TURN).sqrt() { return Err(shallow(middle)) }
                    }
                    facing = !facing;
                }
                // Never expand the closure or loop detection tolerances
                // when taking a longer certified step.
                let local = h.min(h0);
                // back where it began: this step's chord passes the start, a closed curve
                if pts.len() > 3 {
                    let d = sub(q,p);
                    let s = dot(sub(p0,p),d)/dot(d,d);
                    if (0. ..=1.).contains(&s) && crate::util::space::distance(p0,crate::util::space::lerp(p,q,s)) < 0.25*local {
                        closed = true;
                        pts.push(p0);
                        break
                    }
                }
                // **a march that runs back onto its own path has gone round a loop** (#1013): the
                // meeting of two surfaces crosses itself only where one is singular or the two
                // touch, so a march come back onto its path anywhere but its start entered a loop
                // there, and goes round it again (the crossed tori's march on a cap's torus round a
                // swallowtail of a swept sheet, 2.5e-4 across, lapped until its hundred thousand
                // steps ran out, in 780 s). Asked every sixteenth step, of the path but its last
                // four points: back by its start, a closed curve; else it ends where the second lap
                // began, the loop traced once
                if pts.len() > 8 && pts.len() % 16 == 0 {
                    let near = 0.25*local;
                    while 32*(boxes.len()+1) < pts.len()-4 {
                        let k = 32*boxes.len();
                        boxes.push(pts[k..=k+32].iter().fold(([f64::INFINITY;3],[f64::NEG_INFINITY;3]),|(lo,hi),x|
                            (std::array::from_fn(|i| lo[i].min(x[i])),std::array::from_fn(|i| hi[i].max(x[i])))));
                    }
                    if let Some(j) = on_path(&pts,&boxes,q,pts.len()-4,near) {
                        if j < 2 { closed = true; pts.push(p0); break }
                        let mut m = pts.len()-1;
                        while m > 8 && on_path(&pts,&boxes,pts[m],m-4,near).is_some() { m -= 1 }
                        pts.truncate(m+2);
                        if super::debug() { eprintln!("brep:   a march ran back onto its path at {:?}, after {} points",pts[pts.len()-1],pts.len()) }
                        break
                    }
                }
                // **a march whose steps land back where they stood has ended** (#1013): a step that
                // carries it on less than a thousandth of its length, eight running, stands where the
                // projection onto both surfaces can take it no farther (a fitted sheet's foot held
                // there, the crossed tori's sheets beside their touch, each step of 1e-4 landing 1e-8
                // on, a march of a hundred thousand steps each asking whether it had crossed a touch).
                // A regular meeting carries each step on about its length
                if dot(sub(q,p),t) < CARRIED*h {
                    stalled += 1;
                    if stalled >= 8 {
                        if super::debug() { eprintln!("brep:   a march stalled after {} points at {p:?}, h {h:.1e}",pts.len()) }
                        // (its points that stood where the one before them did dropped: a curve ending
                        // in a run of points a rounding apart has no way there — a march from a cone's
                        // apex, where the cone has no gradient, stood seven steps at the apex, and the
                        // loop the other march brought back to it ended with no tangent, its end on the
                        // cone set where the walk stood and its pcurve run backwards between its ends)
                        while pts.len() > 1 && distance(pts[pts.len()-1],pts[pts.len()-2]) <= tol.length() { pts.pop(); }
                        break
                    }
                } else { stalled = 0 }
                if step.is_some() {
                    context::count(Count::CertifiedSteps,1);
                    if longer { context::count(Count::LongerSteps,1) }
                    if prior.is_some() { context::count(Count::Handoffs,1) }
                }
                prior = step;
                pts.push(q);
                if !inside(q,local) { break }
                let sine = norm(there);
                rate = (sine-sine_here)/distance(p,q).max(f64::MIN_POSITIVE);
                if sine < FALLING*sine_here { rate = rate.min(rate_at(q,tq,sine)) }
                sine_here = sine;
                p = q;
                t = tq;
                if let Some(v) = step {
                    h = v.next_step(h,h0,cosine);
                } else {
                    // Keep the existing projection path's recovery schedule.
                    h = (h*1.5).min(h0);
                }
            }
            halves.push(pts);
            if closed || round { break }
        }
        // **a march from a cone's apex leaves it along two branches, each a curve of its own**: the
        // meeting crosses itself at the apex, the two ways out of it along two generators' sides
        // with a corner between them, which a curve fitted through both bent round in a loop on
        // the other nappe (a cone lying along a rod, its apex on the rod's wall: the fit with no
        // gap off was the one whose cut of the cone kept and dropped one shell)
        let apex = !closed && !round && leaving.is_none()
            && apices.iter().any(|&x| distance(x,p0) <= tol.length());
        let pts: Vec<Vec<V>> = if closed { vec![halves.swap_remove(0)] }
        else if round { vec![halves.pop().unwrap()] }
        else if apex {
            // (each from the apex, the steps it stood there before it left dropped)
            halves.into_iter().map(|h| {
                let mut out = vec![h[0]];
                out.extend(h.into_iter().skip(1).skip_while(|&q| distance(q,p0) <= tol.length()));
                out
            }).collect()
        } else {
            let mut back = halves.pop().unwrap();
            back.reverse();
            back.pop();
            back.extend(halves.pop().unwrap());
            vec![back]
        };
        for pts in pts.into_iter().filter(|p| p.len() >= 2) {
            if super::debug() { eprintln!("brep:   a curve of {} points, closed {closed}, from {:?} to {:?}",pts.len(),pts[0],pts[pts.len()-1]); }
            let traced = Traced::new(a.clone(),b.clone(),pts,closed).fitting();
            traced_so_far.push(Curve::Traced(std::sync::Arc::new(traced)));
        }
    }
    // each fitted through the seeds on it, exactly: they are where the faces' boundaries cross, the
    // vertices its edges will end at (a fit within `tol` of the traced points may pass farther from
    // a vertex between them, where a swept surface's curve runs on into its tangent), or a search's
    // inside a face, on the meeting as they are. **One of those is no vertex, and takes no end's
    // place** (`Known::interior`, #1279): within the reach an end gives way to a vertex at
    // (`fitted_smooth`), it is left out. A branch ended at a touch 13 tolerances from a grid seed
    // gave way to it, and stopped short of the point its fellows end at.
    // **One seed a
    // place**: a seed within `tol` of one taken is that vertex again (a crossing seeded once more
    // by another face's edge, 4e-14 off it): placed along the trace only to the search's width below
    // (1e-8 of a step), two such were placed apart and interpolated a hair apart in space, and the
    // cubic magnified their rounding into a swing out along the curve and back, on both surfaces
    // all the way (a ring groove's floor ran 0.17 mm past its corner)
    // **a curve ended short of a touch this trace knows ends at it** (#1013): a march stopped
    // beside a known meeting a little short of a touch along its branch, one whose other branches
    // this trace leaves from (found, perhaps, after the march ran), is carried on to the point the
    // touch is known by — its end within the touch's reach and heading for it. Left a step short,
    // the crossed tori's fourth branch stopped 4.8e-3 short of the touch its three others leave,
    // and the face's cut through it did not close. A touch this trace never met is left to the
    // meeting known beside it (a round's torus touching the plane its boss stands on, at the
    // plane's edge: the march ends at its step) — but where a vertex stands at it (`at_vertices`), the
    // curve is carried on along the touch's own branch: two rounds of a rim's two walls, each tangent
    // to the ledge the rim stands on, touch where their feet cross, and the mitre between them, 3e-3
    // short of that corner beside the feet, cut neither round
    // (their touches found only where an open curve was traced, which may end at one)
    let at_vertices = std::cell::LazyCell::new(|| beside_known.iter().filter_map(|&p| touch_at(p)).filter(|u| !u.branches.is_empty()).collect::<Vec<Touch>>());
    let traced_so_far: Vec<Curve> = traced_so_far.into_iter().flat_map(|c| parted_at(c,&touches,h0,tol)).map(|c| {
        let Curve::Traced(t) = &c else { return c };
        if t.closed || t.pts.len() < 2 { return c }
        let mut pts = t.pts.clone();
        let mut moved = false;
        for end in [0,1] {
            let n = pts.len();
            let (e,before) = if end == 0 { (pts[0],pts[1]) } else { (pts[n-1],pts[n-2]) };
            // (one ending at a touch already ends there, and not at the next touch on)
            if touches.iter().chain(at_vertices.iter()).any(|u| distance(u.at,e) <= tol.on_curve()) { continue }
            let out = sub(e,before);
            let ahead = |u: &&Touch| {
                let d = distance(u.at,e);
                d > tol.length() && d <= 2.*u.radius.max(h0) && dot(sub(u.at,e),out) > 0.7*d*norm(out)
            };
            let Some(u) = touches.iter().filter(ahead).chain(at_vertices.iter().filter(ahead).filter(|u| {
                let way = sub(u.at,e);
                u.branches.iter().any(|&d| dot(d,way).abs() > BRANCH_LEAN*norm(way))
            })).min_by(|x,y| distance(x.at,e).total_cmp(&distance(y.at,e))) else { continue };
            if end == 0 { pts.insert(0,u.at) } else { pts.push(u.at) }
            moved = true;
        }
        if !moved { return c }
        Curve::Traced(std::sync::Arc::new(Traced::new(t.a.clone(),t.b.clone(),pts,false).fitting()))
    }).collect();
    for c in distinct(traced_so_far,tol) {
        let Curve::Traced(t) = &c else { unreachable!() };
        let mut through: Vec<(f64,V)> = Vec::new();
        let ends = [t.pts[0],t.pts[t.pts.len()-1]];
        for &p in &projected {
            if ends.iter().any(|&e| distance(e,p) <= tol.flat()) && !vertices.contains(&p) { continue }
            if through.iter().any(|&(_,q)| distance(q,p) <= tol.length()) { continue }
            let Some(x) = placed_on(&c,t,p,tol) else { continue };
            through.push((x,p));
        }
        curves.push(fitted(t,Tol::new(tol.fit()),&through).unwrap_or_else(|| Curve::Traced(std::sync::Arc::new(Traced::clone(t).kept()))));
    }
    Ok(curves)
}

/// **A traced curve that runs through a touch the trace knows is two, each ending there** (#717): a
/// march whose step ran across the touch unseen — two of them within the step, or one no slope of
/// the two surfaces' sine foretold — and another march found it. A closed curve through one is a
/// curve from the touch round to it.
fn parted_at(c: Curve,touches: &[Touch],h0: f64,tol: Tol) -> Vec<Curve> {
    let Curve::Traced(t) = &c else { return vec![c] };
    let n = t.pts.len()-1;
    let mut cuts: Vec<(f64,V)> = touches.iter().filter(|u| !u.branches.is_empty()).filter_map(|u| {
        if [t.pts[0],t.pts[n]].iter().any(|&e| distance(e,u.at) <= tol.on_curve()) { return None }
        let x = c.inverse(u.at);
        (distance(c.point(x),u.at) <= tol.on_curve()).then(|| (t.index_at(x),u.at))
    }).collect();
    if cuts.is_empty() { return vec![c] }
    cuts.sort_by(|x,y| x.0.total_cmp(&y.0));
    let mut runs: Vec<Vec<V>> = vec![vec![t.pts[0]]];
    let mut next = 1;
    let push = |run: &mut Vec<V>,q: V| if distance(*run.last().unwrap(),q) > tol.length() { run.push(q) };
    for (x,at) in cuts {
        while next <= n && (next as f64) < x { push(runs.last_mut().unwrap(),t.pts[next]); next += 1 }
        let run = runs.last_mut().unwrap();
        drop_crowding(run,at,0.25*h0,tol);
        push(run,at);
        runs.push(vec![at]);
    }
    while next <= n { push(runs.last_mut().unwrap(),t.pts[next]); next += 1 }
    if t.closed && runs.len() > 1 {
        let first = runs.remove(0);
        runs.last_mut().unwrap().extend(first.into_iter().skip(1));
    }
    runs.into_iter().filter(|r| r.len() >= 2)
        .map(|r| Curve::Traced(std::sync::Arc::new(super::geom::Traced::new(t.a.clone(),t.b.clone(),r,false).fitting()))).collect()
}

/// Where along the trace `t` (`c`, the curve it is) the point `p` stands, closely: a seed placed a
/// little past its neighbour in the trace's order doubles a fit back on itself there. None off it.
fn placed_on(c: &Curve,t: &super::geom::Traced,p: V,tol: Tol) -> Option<f64> {
    use crate::util::space::distance;
    let x = c.inverse(p);
    if distance(c.point(x),p) > tol.on_curve() { return None }
    let (mut a,mut b) = ((x-1.).max(0.),(x+1.).min((t.pts.len()-1) as f64));
    let d = |x: f64| distance(t.at(x),p);
    for _ in 0..40 {
        let (m1,m2) = (a+(b-a)*0.382,a+(b-a)*0.618);
        if d(m1) < d(m2) { b = m2 } else { a = m1 }
    }
    Some((a+b)/2.)
}

/// The first step of the path `pts[..upto]` that passes within `near` of `x`, its steps read 32 at
/// a time where `boxes` holds their box.
fn on_path(pts: &[V],boxes: &[(V,V)],x: V,upto: usize,near: f64) -> Option<usize> {
    let step = |j: usize| {
        let (a,d) = (pts[j],sub(pts[j+1],pts[j]));
        let s = (dot(sub(x,a),d)/dot(d,d).max(f64::MIN_POSITIVE)).clamp(0.,1.);
        crate::util::space::distance(x,add(a,scale(d,s))) <= near
    };
    let last = upto.saturating_sub(1);
    for (c,&(lo,hi)) in boxes.iter().enumerate() {
        if 32*c >= last { return None }
        if (0..3).any(|i| x[i] < lo[i]-near || x[i] > hi[i]+near) { continue }
        if let Some(j) = (32*c..(32*c+32).min(last)).find(|&j| step(j)) { return Some(j) }
    }
    (32*boxes.len()..last).find(|&j| step(j))
}

/// **One curve a meeting**: of two traces, one whose points all lie within `8 tol` of the other
/// is that meeting traced again — a march that left a seed on its meeting unrecognised (its chord
/// cutting a turn the seed stands on), traced once more from it — and is dropped: the other where
/// it reaches farther, else whichever took the shorter longest step, its chords cutting no turn the
/// other's do. Read on the traces, before either is fitted, so the one kept is fitted through every
/// seed on the meeting; two edges along one meeting split no cell (`vthread.sv`'s fan: the split
/// took the copy whose fit ran 3.4e-6 off it).
fn distinct(traced: Vec<Curve>,tol: Tol) -> Vec<Curve> {
    // up to 33 of its points, evenly by index and its ends among them (on both surfaces already),
    // and its longest step
    let read = |t: &super::geom::Traced| {
        let (n,m) = (t.pts.len()-1,(t.pts.len()-1).min(32));
        let pts: Vec<V> = (0..=m).map(|k| t.pts[k*n/m]).collect();
        (pts,t.pts.windows(2).map(|w| distance(w[0],w[1])).fold(0.,f64::max))
    };
    // (its ends within two marches' slack: each lands within `16 tol` past a patch's edge, which
    // its edge's vertex trims, so one reaching that much farther reaches no farther)
    let along = |pts: &[V],c: &Curve| pts.iter().enumerate().all(|(k,&p)| {
        distance(c.point(c.inverse(p)),p) <= if k == 0 || k+1 == pts.len() { 2.*tol.flat() } else { tol.on_curve() }
    });
    let mut kept: Vec<(Curve,Vec<V>,f64)> = Vec::new();
    'next: for c in traced {
        let Curve::Traced(t) = &c else { unreachable!() };
        let (pc,hc) = read(t);
        for k in kept.iter_mut() {
            let c_on_k = along(&pc,&k.0);
            if c_on_k && k.2 <= hc { continue 'next }
            if along(&k.1,&c) { *k = (c,pc,hc); continue 'next }
            if c_on_k { continue 'next }
        }
        kept.push((c,pc,hc));
    }
    kept.into_iter().map(|(c,..)| c).collect()
}

/// A march ended at a touch (`touched`): its points crowding the touch dropped, the touch its last,
/// and the touch known, once, for the branches no curve arrives along to be traced from. **One touch,
/// one point** (#1013): a touch known already within `8 tol` is that touch, and the march ends at the
/// point it is known by, the one its other branches leave from. Settled again from this march, a
/// touch between two sheets (the crossed tori's, where both sweeps pass through one pose) stood
/// 8.4e-6 from where it was first found, two vertices twice the tolerance apart: the four branches
/// ended two at each, and the cut of the face through the touch did not close.
fn end_at_touch(pts: &mut Vec<V>,touches: &mut Vec<Touch>,touched: Touch,h0: f64,tol: Tol) {
    let at = match touches.iter().find(|u| distance(u.at,touched.at) <= tol.on_curve()) {
        Some(u) => u.at,
        None => { let at = touched.at; touches.push(touched); at }
    };
    drop_crowding(pts,at,0.25*h0,tol);
    pts.push(at);
}

/// **The steps crowding a march's end dropped**, `end` about to be pushed: a fit through points a
/// step's ten-thousandth apart turns sharply between them, so the last points within `reach` of
/// `end` go, but only while the chord from the point kept before them to `end` passes within
/// `tol` of each: a point that carries the curve's turn stays, however near the end. By distance
/// alone a turn sharper than `reach` was cut to a chord across it (a sharp rim's fan: a meeting
/// 0.09 mm long, `reach` 0.05), and its fit and the edge made from it ran off the surfaces there.
fn drop_crowding(pts: &mut Vec<V>,end: V,reach: f64,tol: Tol) {
    let mut keep = pts.len();
    for k in (1..pts.len()).rev() {
        if distance(pts[k],end) >= reach { break }
        if !pts[k..].iter().all(|&m| segment_distance(m,pts[k-1],end) <= tol.length()) { break }
        keep = k;
    }
    pts.truncate(keep);
}

/// Once every start is traced: from a touch where two surfaces' meeting has branches crossing, each
/// half-branch no traced curve arrives along, queued as a start leaving that way. A curve arrives
/// along the half-branch **nearest the way it leaves the touch**, and no other (#716): two branches
/// crossing at a small angle each passed for the other's curve, and one was never traced. (Where the
/// two touch along a line through the point, `touch` reads none: a branch read a few degrees off the
/// line was marched along the touch, and refused as nearly touching, #1170.)
fn queue_branches(starts: &mut Vec<(V,Option<V>)>,t: &Touch,traced: &[Curve],tol: Tol) {
    for (i,&d) in t.branches.iter().enumerate() {
        // a curve arrives along it where a point of the curve stands out that way from the touch
        let probe = add(t.at,scale(d,t.radius.max(tol.clear())));
        let arrived = traced.iter().any(|c| {
            let out = sub(c.point(c.inverse(probe)),t.at);
            norm(out) <= 2.*t.radius.max(tol.clear())+tol.on_curve() && dot(out,d) > 0.7*norm(out)
                && t.branches.iter().enumerate().all(|(j,&e)| j == i || dot(out,e) < dot(out,d))
        });
        if !arrived { starts.push((t.at,Some(d))); }
    }
}

/// Whether the search for unseen meetings (`unseen`) can answer for a surface, as either side:
/// one with closed-form bounds on its derivatives and a signed distance for its implicit. A
/// section carried (`Blend`) has the bounds but no such distance: it is `searched_over` alone.
pub(crate) fn searchable(s: &Surface) -> bool {
    match s {
        Surface::Defined(_,d) if d.of::<super::blend::Blend>().is_some() => false,
        Surface::Affine(m) => searchable(&m.of),
        _ => searched_over(s),
    }
}

/// Whether the search for unseen meetings can walk a surface's parameters (`unseen`'s `a`): one
/// with closed-form bounds on its derivatives — a `searchable` surface, or a section carried by a
/// slide or a screw whose sections' rates are bounded in closed form (`blend_bounds`) — met with a
/// `searchable` one, whose signed distance the cells are read against.
pub(crate) fn searched_over(s: &Surface) -> bool { derivative_bounds(s,[0.,0.]).is_some() }

/// Bounds over the parameter strip `v` of a surface's derivatives, whatever its `u`: the largest
/// sizes of `S_u`, `S_v`, `S_uu`, `S_uv`, `S_vv`. An analytic surface's, and a section carried by a
/// slide or a screw (`blend_bounds`); none for a curve swept along a line or turned, a sheet, a
/// family's wall or an offset.
pub fn derivative_bounds(s: &Surface,[v0,v1]: [f64;2]) -> Option<[f64;5]> {
    match *s {
        Surface::Plane(_) => Some([1.,1.,0.,0.,0.]),
        Surface::Cylinder(_,r) => Some([r,1.,r,0.,0.]),
        Surface::Cone(_,r,a) => {
            let sa = a.dsin();
            let q = (r+v0*sa).abs().max((r+v1*sa).abs());
            Some([q,1.,q,sa.abs(),0.])
        }
        Surface::Sphere(_,r) => Some([r;5]),
        // each derivative the preimage's mapped, no longer than its greatest stretch makes it
        Surface::Affine(ref m) => derivative_bounds(&m.of,[v0,v1]).map(|b| b.map(|x| x*m.stretch[1])),
        // `S_u` and `S_uu` are the parallel's radius `|big + r cos v|`, as large as the strip
        // makes it: no more than its parallels', which shrink to nothing at a spindle's or a horn's
        // pole (#996: read as the widest parallel's, a strip beside the pole, all one point, was
        // halved along `u` four million times)
        Surface::Torus(_,big,r) => {
            // cos over the strip, enclosed outward (a turn's worth or more: all of [−1, 1])
            let [lo,hi] = crate::util::interval::Interval::new(v0.min(v1),v0.max(v1))
                .and_then(|v| v.sin_cos_periodic()).map_or([-1.,1.],|(_,c)| c.bounds());
            let q = (big+r*lo).abs().max((big+r*hi).abs());
            Some([q,r.abs(),q,r.abs(),r.abs()])
        }
        Surface::Defined(_,ref d) => d.of::<super::blend::Blend>().and_then(|b| blend_bounds(b,[v0,v1])),
        Surface::Extrusion(..) | Surface::Revolution(..) | Surface::BSpline(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

/// A section's bounds for `blend_bounds`, over its stretch `t`: the largest sizes of its rate and
/// its second rate in its own parameter, and a ball holding it (its centre and radius). A line's,
/// a circle's, an ellipse's in closed form, a polynomial spline's by its hodographs and its poles'
/// hull; none for any other.
fn section_bounds(c: &Curve,[t0,t1]: [f64;2]) -> Option<([f64;2],V,f64)> {
    match *c {
        Curve::Line {p,d} => {
            let (a,z) = (add(p,scale(d,t0)),add(p,scale(d,t1)));
            Some(([norm(d),0.],scale(add(a,z),0.5),0.5*distance(a,z)))
        }
        Curve::Circle(f,r) => Some(([r.abs();2],f.o,r.abs())),
        Curve::Ellipse(f,a,b) => { let m = a.abs().max(b.abs()); Some(([m;2],f.o,m)) }
        Curve::BSpline(ref s) => {
            let rates = s.derivative_bounds()?;
            let (lo,hi) = super::geom::hull(s.poles.iter().copied());
            let o = scale(add(lo,hi),0.5);
            Some((rates,o,s.poles.iter().map(|&q| distance(q,o)).fold(0.,f64::max)))
        }
        _ => None,
    }
}

/// **Bounds over the strip `v` of a carried section's derivatives** (`Blend`, `S(u, v) =
/// C_v(L(u, v))`, `L = (1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb)`, `C_v` a slide by `v δ` or a screw
/// turning `θ v` about its axis through `c` and rising `α v`): every derivative of `S` is `C_v`'s
/// turn of `L`'s, and of the turn's own rate — at most `|θ|` times the length it turns. So with
/// `w₀`, `w₁` the most `|1 − v|`, `|v|` reach on the strip, `|L_u| ≤ w₀|A′||Δa| + w₁|B′||Δb|`,
/// `|L_uu|` likewise by the second rates, `|L_v| = |B − A|`, `|L_uv| ≤ |A′||Δa| + |B′||Δb|` (none where
/// the two sections are one), `|L − c|` by the balls holding the sections, and
/// `|S_u| ≤ |L_u|`, `|S_uu| ≤ |L_uu|`, `|S_v| ≤ |θ||L − c| + |L_v| + |α|` (a slide's `|L_v| + |δ|`),
/// `|S_uv| ≤ |θ||L_u| + |L_uv|`, `|S_vv| ≤ θ²|L − c| + 2|θ||L_v|`. None where a section has no
/// bounds in closed form (`section_bounds`). What does not hang on the strip is read once
/// (`BlendBounds::of`), and the strip's own bounds from it (`over`): a search asks them of every
/// cell.
fn blend_bounds(b: &super::blend::Blend,v: [f64;2]) -> Option<[f64;5]> { BlendBounds::of(b).map(|k| k.over(v)) }

/// What `blend_bounds` reads of a carried section before the strip: each section's rate and second
/// rate, scaled to the patch's `u` (`|A′||Δa|`, `|A″|Δa²`), the ball holding it, `|B − A|`'s bound
/// and `|L_uv|`'s, and the carry.
struct BlendBounds { rate: [f64;2],second: [f64;2],balls: [(V,f64);2],apart: f64,cross: f64,carry: Carry }

impl BlendBounds {
    fn of(b: &super::blend::Blend) -> Option<BlendBounds> {
        let ([sa,ka],oa,ra) = section_bounds(&b.a,b.ta)?;
        let ([sb,kb],ob,rb) = section_bounds(&b.b,b.tb)?;
        let (da,db) = ((b.ta[1]-b.ta[0]).abs(),(b.tb[1]-b.tb[0]).abs());
        let one = b.a == b.b && b.ta == b.tb;
        let (apart,cross) = if one { (0.,0.) } else { (distance(oa,ob)+ra+rb,sa*da+sb*db) };
        Some(BlendBounds {rate:[sa*da,sb*db],second:[ka*da*da,kb*db*db],balls:[(oa,ra),(ob,rb)],apart,cross,carry:b.carry})
    }
    /// The bounds over the strip `[v0, v1]`.
    fn over(&self,[v0,v1]: [f64;2]) -> [f64;5] {
        let w = [(1.-v0).abs().max((1.-v1).abs()),v0.abs().max(v1.abs())];
        let lu = w[0]*self.rate[0]+w[1]*self.rate[1];
        let luu = w[0]*self.second[0]+w[1]*self.second[1];
        let (lv,luv) = (self.apart,self.cross);
        match self.carry {
            Carry::Line {delta} => [lu,lv+norm(delta),luu,luv,0.],
            Carry::Screw {center,angle,advance,..} => {
                let lc = (0..2).map(|k| w[k]*(distance(self.balls[k].0,center)+self.balls[k].1)).sum::<f64>();
                let th = angle.abs();
                [lu,th*lc+lv+advance.abs(),luu,th*lu+luv,th*th*lc+2.*th*lv]
            }
        }
    }
}

/// **How far from `p` a searchable surface's points within `r` of `p` reach along it**: a length
/// `r'` such that each point `q` of `s` within `r` of `p` (a point of `s`) is joined to `p` by a
/// path on `s` that keeps within `r'` of `p` — so a face of `s` holding such a point and not `p`
/// has boundary within `r'` of `p` (#961). `None` where that is not shown: the ball reaches across
/// a cylinder or a tube, to a cone's other nappe or apex, to an axis, or to a horn or a spindle
/// torus's other sheet, which meets its own on the axis (`None` is always sound: nothing is read
/// as clear).
///
/// The bounds, each by a path exhibited (`tests/countersink.rs` holds them to seeded samples):
/// * a plane: the segment `pq`, within `|pq| ≤ r`.
/// * a sphere: the shorter great-circle arc from `p` to `q`, along which the chord from `p` only
///   grows, so within `r`.
/// * a cylinder of radius `R ≥ 2r`: the helix straight in its parameters from `p` to `q` the shorter
///   way round; its chord from `p` is `√((2R sin(tφ/2))² + (tz)²)` at `t ∈ [0, 1]`, growing in `t`
///   while `φ ≤ π`, which holds (the two stand within `r ≤ R/2` across the axis), so within `r`.
/// * the surfaces of revolution about an axis, `p` at `ρ ≥ 2r` from it (the cone and the torus):
///   `q`'s projection square to the axis is within `r` of `p`'s, so their azimuths differ by `φ`
///   with `ρ sin φ ≤ r` and `φ < 90°` (at `90°` or more the projection is `ρ > r` off), hence
///   `sin φ ≤ 1/2`, `φ ≤ 30°`. `p` turned about the axis to `q`'s azimuth is `p'`, the arc of its
///   parallel within its chord `2ρ sin(φ/2) = ρ sin φ / cos(φ/2) ≤ r / cos 15° < 1.036 r` of `p`.
///   - a cone, `p` at `d` from its apex with `d min(1, |sin 2α|) ≥ 2r` (`α` its half-angle): a
///     generator of the other nappe makes an angle `θ ≥ π − 2α` with `p`'s, so stands
///     `d sin θ ≥ d sin 2α` off `p` where `θ < 90°` and `d` (the apex) otherwise — so `q` is on
///     `p`'s nappe, on the one generator of it at `q`'s azimuth, which holds `p'`: the segment
///     `p'q` is within `max(|pp'|, |pq|) < 1.036 r` of `p` (a ball is convex). Reach `< 2r`.
///   - a torus of `minor ≥ 2r`, `p` farther than `r` from the circle of radius `minor` about
///     the point `|big|` across the axis from its tube's in its meridian half-plane: each
///     meridian half-plane holds the arcs, on its side of the axis, of two circles of that
///     radius, about `(±|big|, 0)`; a ring torus's (`minor < |big|`, a tube that keeps off the
///     axis) second lies wholly across the axis, a spindle's (`minor > |big|`) is its lemon,
///     which meets the outer sheet at the two poles on the axis, and a horn's touches the first
///     there. A point's distance from a surface of revolution is its distance in its meridian
///     half-plane from the meridian, so no point of the other sheet is within `r` of `p`: the
///     half-plane at `q`'s azimuth holds `p'` and `q` on one circle, `|p'q| < 2.036 r` apart;
///     the shorter arc between them stands within its sagitta
///     `minor − √(minor² − |p'q|²/4) ≤ 2r − √(4r² − 1.036² r²) < 0.29 r` of the chord `p'q`, which
///     is within `1.036 r` of `p`, at `ρ > 0.7 r` (on the sheet's side of the axis). Reach
///     `< 1.33 r < 2r`.
/// * an affine image of a preimage surface: a point within `r` of `p` has its preimage within
///   `r / σ_min` of `p`'s, joined there by a path within the preimage's reach, which the map
///   stretches by at most `σ_max`.
pub fn disc_reach(s: &Surface,p: V,r: f64) -> Option<f64> {
    let [x,y,z] = s.frame().local(p);
    let rho = x.dhypot(y);
    match *s {
        Surface::Plane(_) | Surface::Sphere(..) => Some(r),
        Surface::Cylinder(_,big) => (2.*r <= big.abs()).then_some(r),
        Surface::Cone(_,big,a) => {
            let (sa,ca) = a.dsin_cos();
            // a cone of no lean is the cylinder of its radius
            let apex = if sa.abs() > part::PARALLEL { -big*ca/sa } else { return (2.*r <= big.abs()).then_some(r) };
            let d = rho.dhypot(z-apex);
            (2.*r <= rho && 2.*r <= d*(2.*sa*ca).abs().min(1.)).then_some(2.*r)
        }
        // `big` may be negative (the tube's circle drawn in the opposite half-plane): the two
        // circles of a meridian half-plane stand about `±|big|` whatever its sign, `p` on the
        // nearer and the other's sheet (a spindle's lemon, or its outer sheet from the lemon)
        // kept out of the ball
        Surface::Torus(_,big,minor) => {
            let (big,minor) = (big.abs(),minor.abs());
            let [own,other] = [(rho-big).dhypot(z),(rho+big).dhypot(z)].map(|d| (d-minor).abs());
            let (near,far) = (own.min(other),own.max(other));
            (2.*r <= minor && 2.*r <= rho && far > r+near).then_some(2.*r)
        }
        Surface::Affine(ref m) => {
            let [lo,hi] = m.stretch;
            if !(lo > 0.) { return None }
            disc_reach(&m.of,m.back.point(p),r/lo).map(|q| q*hi)
        }
        Surface::Extrusion(..) | Surface::Revolution(..) | Surface::Defined(..) | Surface::BSpline(..)
            | Surface::Offset(..) | Surface::Tube(..) => None,
    }
}

/// Points along a traced curve, or a fitted one, no farther apart than `spacing` (a traced curve's
/// chords: they pass within a sagitta of it far smaller than the spacing).
fn samples_along(c: &Curve,spacing: f64) -> Vec<V> {
    // even in the parameter, twice as many as its sampled speed asks
    let even = |t0: f64,t1: f64,length: f64| -> Vec<V> {
        let n = (2.*length/spacing).ceil().clamp(1.,MOST_POINTS) as usize;
        (0..=n).map(|j| c.point(t0+(t1-t0)*j as f64/n as f64)).collect()
    };
    match c {
        Curve::Traced(t) => t.pts.windows(2).flat_map(|w| {
            let n = (crate::util::space::distance(w[0],w[1])/spacing).ceil().clamp(1.,MOST_POINTS) as usize;
            (0..n).map(move |j| crate::util::space::lerp(w[0],w[1],j as f64/n as f64))
        }).chain(t.pts.last().copied()).collect(),
        Curve::BSpline(b) => { let [t0,t1] = b.domain(); even(t0,t1,c.speed()*(t1-t0)) }
        _ => match c.period() { Some(p) => even(0.,p,c.speed()*p),None => Vec::new() },
    }
}

/// A point where `b` meets a face of `a` that no curve of `known` passes near: what an edge's
/// crossing cannot seed — a closed curve lying inside both faces. `domain` is a box of `a`'s
/// parameters holding the face, and the search keeps to the faces' shared box `[lo, hi]`.
///
/// The box is halved, the longer side in space first, and each cell answered three ways: clear of
/// `b` (shown, not sampled: `b`'s implicit is a signed distance, so it changes by no more than the
/// distance moved — the cell's reach from its middle — and, where the cell keeps clear of where
/// `b`'s level sets focus, by no more than its first-order change and a bound on its second);
/// beside a known curve, once no wider than `leaf`; or holding a point pulled onto both surfaces
/// from its middle, new and returned. A cell answering none of these is halved again, down to a
/// few tolerances — below that its meeting with `b` is not resolved, and that is refused, never
/// guessed. Two curves nearer than `leaf` are not told apart. `Ok(None)`: every part of the face is
/// clear of `b` or beside a known curve. Both surfaces must be `searchable`.
pub fn unseen(a: &Surface,domain: [[f64;2];2],b: &Surface,known: &[Curve],lo: V,hi: V,tol: f64) -> Result<Option<V>,KernelError> {
    let tol = Tol::new(tol);
    unseen_beside(a,domain,b,known,&[],&mut |_| false,&mut |_,_| false,lo,hi,tol)
}

/// `unseen`, known also the curves `stretches` over their stretches (edges the two touch along),
/// and a cell whose meeting (its middle pulled onto both) is `beside` a known meeting (a point
/// where the two touch alone, its branches traced up to it) answered as beside a known curve.
/// A cell down to `leaf` that is `clear` of the faces searched for is answered as clear of `b`, and
/// never refused: `clear(p, r)` says no point within `r` of `p` lies on both faces, so whatever the
/// two surfaces do there is no part of their faces' meeting (#961: the face's box of parameters,
/// grown past its edges and a cone's past its apex onto the other nappe, and the faces' shared
/// box reach where the surfaces run on past both faces). Without faces (`unseen`, a meeting over
/// boxes) nothing is clear.
#[allow(clippy::too_many_arguments)]
pub(crate) fn unseen_beside(a: &Surface,domain: [[f64;2];2],b: &Surface,known: &[Curve],stretches: &[(&Curve,[f64;2])],
    beside: &mut dyn FnMut(V) -> bool,clear: &mut dyn FnMut(V,f64) -> bool,lo: V,hi: V,tol: Tol) -> Result<Option<V>,KernelError> {
    // a cap on the cells asked, far past any face this kernel builds, that a pathology ends at
    const CELLS: usize = 4_000_000;
    let pad = tol.pad();
    if (0..3).any(|k| !(hi[k]+pad >= lo[k]-pad)) { return Ok(None) }
    let diag = norm(sub(hi,lo));
    let leaf = (a.feature_within(lo,hi).min(b.feature_within(lo,hi)).min(diag)/64.).max(diag*LEAST_STEP).max(tol.flat());
    let floor = (leaf*part::FINE).max(tol.pad());
    // the known curves' points, filed by place, read within a cell's reach of its middle
    let spacing = leaf/2.;
    let mut grid = crate::util::space::Grid::new(2.*leaf+spacing);
    let mut along: Vec<V> = Vec::new();
    for c in known { for p in samples_along(c,spacing) { grid.insert(p,along.len() as u32); along.push(p); } }
    for &(c,[t0,t1]) in stretches {
        let n = (2.*c.speed()*(t1-t0).abs()/spacing).ceil().clamp(1.,MOST_POINTS) as usize;
        for j in 0..=n { let p = c.point(t0+(t1-t0)*j as f64/n as f64); grid.insert(p,along.len() as u32); along.push(p); }
    }
    // a cone's apex the other touches there alone is a meeting known, a point (`apex_alone`)
    let tips = [tips_of(a),tips_of(b)];
    for &(_,_,apex) in tips.iter().flatten() {
        if apex_alone(a,b,&tips,apex,tol) { grid.insert(apex,along.len() as u32); along.push(apex); }
    }
    let near_known = |p: V,within: f64| {
        let mut hit = false;
        grid.around(p,|i| if !hit && crate::util::space::distance(along[i as usize],p) <= within { hit = true });
        hit
    };
    let probe = super::geom::Traced::new(a.clone(),b.clone(),vec![],false);
    // (a carried section's bounds read once, each cell's strip from them)
    let carried = a.defined::<super::blend::Blend>().and_then(BlendBounds::of);
    let mut cells = vec![domain];
    let mut asked = 0;
    while let Some([[u0,u1],[v0,v1]]) = cells.pop() {
        asked += 1;
        if asked > CELLS {
            return Err(KernelError::failed(format!("a {} and a {}: the search for where they meet asked {CELLS} cells without settling, not built yet",
                a.kind(),b.kind())))
        }
        let bounds = match &carried { Some(k) => Some(k.over([v0,v1])),None => derivative_bounds(a,[v0,v1]) };
        let Some([mu,mv,muu,muv,mvv]) = bounds else {
            return Err(KernelError::failed(format!("a {} cannot be searched for where it meets a {}",a.kind(),b.kind())))
        };
        let (hu,hv) = ((u1-u0)/2.,(v1-v0)/2.);
        let mid = [(u0+u1)/2.,(v0+v1)/2.];
        let (p,su,sv) = a.d1(mid);
        // every point of the cell is within `reach` of its middle
        let reach = mu*hu+mv*hv;
        if (0..3).any(|k| p[k]+reach < lo[k]-pad || p[k]-reach > hi[k]+pad) { continue }
        let g = b.implicit(p);
        if g.abs() > reach { continue }
        if let Some(k) = curvature_bound(b,p,reach) {
            let n = b.gradient(p);
            let slope = dot(n,su).abs()*hu+dot(n,sv).abs()*hv;
            let bend = k*reach*reach+muu*hu*hu+2.*muv*hu*hv+mvv*hv*hv;
            if g.abs()-slope-bend/2. > 0. { continue }
        }
        if reach <= leaf {
            if near_known(p,2.*reach+spacing) { continue }
            // every meeting the cell may hold is within its reach of its middle, on `a`
            if clear(p,reach) { continue }
            let q = probe.project(p);
            if beside(q) { continue }
            if off_both(a,b,q) <= tol.flat() {
                // a meeting beyond the shared box is on neither face; one on a known curve says
                // nothing of this cell, which is halved
                if (0..3).any(|k| q[k] < lo[k]-pad || q[k] > hi[k]+pad) { continue }
                // nor is one off either face (#996): a curve through it lies outside the faces, or
                // crosses an edge into them where that edge's crossing seeds it; traced from here —
                // a turn's tube a ten-thousandth inside the leg it meets, crossing the leg's
                // cylinder run on past its end in a shallow curve under the seam — it is a march of
                // a hundred thousand points that no face keeps. The cell is halved, for what else
                // it holds
                // (nor is one past a patch's edge, where its implicit runs on, #1914: a plane through the
                // corner alone of the wall a leaning boss's foot sweeps meets the wall run on, thousandths
                // off the corner, where no march that keeps to the patch goes, held to it as a march is, `lands`)
                let past = |s: &Surface| s.off_patch(q).is_some_and(|d| d > tol.flat());
                if !near_known(q,spacing) && !clear(q,tol.flat()) && !past(a) && !past(b) { return Ok(Some(q)) }
            }
            if reach <= floor {
                return Err(KernelError::failed(format!("a {} and a {} come within {:.1e} of each other at [{:.4}, {:.4}, {:.4}] and no meeting was \
                    found there: whether they touch is not resolved, not built yet",a.kind(),b.kind(),g.abs(),p[0],p[1],p[2])))
            }
        }
        if mu*hu >= mv*hv { cells.push([[mid[0],u1],[v0,v1]]); cells.push([[u0,mid[0]],[v0,v1]]); }
        else { cells.push([[u0,u1],[mid[1],v1]]); cells.push([[u0,u1],[v0,mid[1]]]); }
    }
    if super::debug() {
        eprintln!("brep:   a {} over {domain:?} is clear of a {} but for {} known curve(s), in {asked} cells (leaf {leaf:.1e})",
            a.kind(),b.kind(),known.len());
    }
    Ok(None)
}

/// **An open traced curve as a cubic B-spline** (`fitted_smooth`), and where one smooth cubic is
/// left off the surfaces between its points, **the curve fitted piece by piece between the lines
/// it crosses where either surface's curvature jumps** (`Surface::curvature_seams`): the meeting
/// turns its curvature at once there, which no cubic of two continuous derivatives follows but by
/// halving without end, as a canal's fit is broken at its contact's such crossings
/// (`fillet::knot_crossings`). The pieces join at the crossing's own point, a knot of the degree's
/// multiplicity (`BSpline::joined`). A well's transom of splines and lines met by its side wall was
/// left 7.7e-6 off the transom over two fifths of its length, at a tolerance of 5.6e-8.
///
/// **None where every fit is left off** (#880): the trace itself is the curve then, on both surfaces
/// to rounding wherever it is read. The nearest fit was given in its place, and nothing told its
/// caller it had missed: an edge up to a thousand tolerances off its faces said it stood on them.
fn fitted(t: &super::geom::Traced,tol: Tol,through: &[(f64,V)]) -> Option<Curve> {
    if let Some(c) = fitted_smooth(t,tol,through,&[]) { return Some(c) }
    if t.closed || t.pts.len() < 2 { return None }
    let eased: Vec<Eased> = [false,true].into_iter().filter_map(|far| Eased::of(t,far,tol)).collect();
    if !eased.is_empty() {
        if let Some(c) = fitted_smooth(t,tol,through,&eased) { return Some(c) }
    }
    pieces_between_seams(t,tol,through)
}

/// **A trace's last stretch eased onto an end carried off its branch** (#1972). Beside a touch a
/// branch's end is carried to a vertex the two surfaces cannot tell it from (`Known::end`, a touch held
/// at one), some `D` along the surfaces, a thousand tolerances and more. The trace between its points is
/// still pulled onto the branch, so the nearer the end it is read the sharper it turns to it, and a cubic
/// refined there follows a corner. But a point `s` from the touch and `d` off the branch stands off the
/// surfaces by about `s d` times how fast they part, so the curve may come to the vertex smoothly: off
/// the branch by `D (1 - w)⁴`, `w` the part run of a stretch short enough for that to keep within reach.
///
/// The branch is read as the trace's nearest place to the end still told from the other branch, `to`, and
/// run on straight from there: nearer, a point between the two is on both to rounding, or pulled to
/// neither. `over` is the part of that run the end is eased in, from the end.
///
/// **However short the stretch, it crosses from one branch to the other, over the rise between them**: up
/// to the tolerance itself (`boolean`'s `leaves`), past which the end was not carried. So no fit stands
/// nearer the surfaces than that there, and `off` is how far this one is let.
struct Eased<'t> { on: &'t Surface,end: f64,from: f64,to: V,slope: V,aside: V,over: f64,off: f64 }

impl<'t> Eased<'t> {
    /// The longest such stretch at an end of `t` (its last where `far`), of the first step's halves, whose
    /// points all stand within what a fit is held to (`Tol::pad`, a little left for the fit, `HELD`); or,
    /// the rise it crosses as high as that, the longest within as little over the rise, and never past
    /// what the end was carried by (`Tol::both`). None where the surfaces do not stand all but parallel
    /// at the end, or no stretch keeps within that.
    fn of(t: &'t super::geom::Traced,far: bool,tol: Tol) -> Option<Eased<'t>> {
        let last = (t.pts.len()-1) as f64;
        let (end,sign) = if far { (last,-1.) } else { (0.,1.) };
        let e = t.pts[end as usize];
        if norm(cross(unit(t.a.gradient(e)),unit(t.b.gradient(e)))) >= SHALLOW { return None }
        let read = |from: f64| {
            let to = if from.fract() == 0. { t.pts[from as usize] } else { t.at(t.parameter_at_index(from)) };
            let way = cross(t.a.gradient(to),t.b.gradient(to));
            if off_both(&t.a,&t.b,to) > tol.root() || !(norm(way) > part::NOUGHT) { return None }
            // the branch run on straight from there to beside the end, and how far that is from the end
            let (back,way) = (sub(e,to),unit(way));
            let slope = scale(way,dot(back,way));
            Some(Eased {on:&t.a,end,from,to,slope,aside:sub(back,slope),over:1.,off:tol.pad()})
        };
        let mut tried = Vec::with_capacity(EASED);
        let mut eased = read(end+sign)?;
        for _ in 0..EASED {
            let worst = (1..16).map(|k| off_both(&t.a,&t.b,eased.point(eased.part(k as f64/16.)))).fold(0.,f64::max);
            let nearer = if eased.over == 1. { read(0.5*(eased.end+eased.from)) } else { None };
            let next = nearer.unwrap_or(Eased {over:0.5*eased.over,..eased});
            tried.push((worst,eased));
            if worst <= HELD*tol.pad() { break }
            eased = next;
        }
        let rise = tried.iter().fold(f64::INFINITY,|r,x| r.min(x.0));
        let (worst,eased) = tried.into_iter().find(|x| x.0 <= (HELD*tol.pad()).max(rise/HELD))?;
        let off = (worst/HELD).max(tol.pad());
        // (the fit's tolerance a part of the arrangement's, whose own this reach is, `Tol::fit`)
        if !(off <= Tol::new(tol.pad()).both()) { return None }
        if super::debug() { eprintln!("brep:   a trace's end eased over {:.1e}, {:.1e} aside",eased.over*norm(eased.slope),norm(eased.aside)) }
        Some(Eased {off,..eased})
    }
    /// The trace's index `f` of the way from the end to where it is no longer eased.
    fn part(&self,f: f64) -> f64 { self.end+f*self.over*(self.from-self.end) }
    /// Whether the index `x` of the trace stands between the end and where the branch is read from.
    fn holds(&self,x: f64) -> bool { (x-self.end)*(x-self.from) < 0. }
    /// The curve's point at the index `x`, `holds` of it.
    fn point(&self,x: f64) -> V {
        let out = (x-self.end)/(self.from-self.end);
        let left = (1.-out/self.over).max(0.);
        let p = add(add(self.to,scale(self.slope,1.-out)),scale(self.aside,left*left*left*left));
        self.on.point(self.on.inverse(p))
    }
}

/// How many times the stretch a trace's end is eased over is halved from its first step (`Eased::of`).
const EASED: usize = 16;

/// What part of a fit's reach an eased end's points keep within, the rest the fit's own.
const HELD: f64 = 0.9;

/// `t` fitted between its crossings of its surfaces' curvature seams (`fitted`); none where it
/// crosses none, or more than it has steps, or a piece has no fit.
fn pieces_between_seams(t: &super::geom::Traced,tol: Tol,through: &[(f64,V)]) -> Option<Curve> {
    let lines: Vec<(&Surface,Vec<(usize,f64)>)> = [&t.a,&t.b].into_iter()
        .map(|s| (s,(0..2).flat_map(|k| s.curvature_seams(k).into_iter().map(move |x| (k,x))).collect::<Vec<_>>()))
        .filter(|(_,l)| !l.is_empty()).collect();
    if lines.is_empty() { return None }
    let last = t.pts.len()-1;
    // (one foot a surface, whatever its lines: a fitted sheet's offset has one at every knot)
    let sides = |p: V| -> Vec<bool> {
        lines.iter().flat_map(|(s,l)| { let uv = s.inverse(p); l.iter().map(move |&(k,x)| uv[k] > x) }).collect()
    };
    let one = |p: V,mut j: usize| -> bool {
        let mut of = lines.iter();
        let (s,(k,x)) = loop { let (s,l) = of.next().expect("a line of these"); if j < l.len() { break (s,l[j]) } j -= l.len(); };
        s.inverse(p)[k] > x
    };
    let at = |x: f64| t.at(t.parameter_at_index(x));
    // where the trace crosses each, by the index of its points, halved to a point of its own
    let mut cuts: Vec<f64> = Vec::new();
    let on: Vec<Vec<bool>> = t.pts.iter().map(|&p| sides(p)).collect();
    let crossed: Vec<(usize,usize)> = (1..=last).flat_map(|i| {
        let (before,after) = (&on[i-1],&on[i]);
        (0..before.len()).filter(|&j| before[j] != after[j]).map(move |j| (i,j))
    }).collect();
    // (more of them than steps: the surface is knotted finer than the trace is read, and has no
    // stretch between two for a piece to follow)
    if crossed.len() > last { return None }
    for (i,j) in crossed {
        let (mut a,mut b) = ((i-1) as f64,i as f64);
        while b-a > part::PARAM_SLACK { let m = 0.5*(a+b); if one(at(m),j) == on[i-1][j] { a = m } else { b = m } }
        cuts.push(0.5*(a+b));
    }
    // (one no farther from an end, or from another, than a curve on both stands off is there. Two
    // crossed within an eighth of a step, each more than that from the other, are each a break: the
    // second passed over, a rim's meeting with its deck was fitted across it, 30 tolerances off)
    cuts.sort_by(f64::total_cmp);
    let there = |x: f64,p: V| distance(at(x),p) <= tol.on_curve();
    cuts.retain(|&x| !there(x,t.pts[0]) && !there(x,t.pts[last]));
    cuts.dedup_by(|x,y| there(*x,at(*y)));
    if cuts.is_empty() { return None }
    let ends: Vec<(f64,V)> = std::iter::once((0.,t.pts[0])).chain(cuts.into_iter().map(|x| (x,at(x)))).chain([(last as f64,t.pts[last])]).collect();
    let mut joined: Option<super::nurbs::BSpline> = None;
    for w in ends.windows(2) {
        let ((a,p),(b,q)) = (w[0],w[1]);
        let inner = (0..=last).filter(|&i| i as f64 > a+0.125 && (i as f64) < b-0.125).map(|i| t.pts[i]);
        let piece = super::geom::Traced::new(t.a.clone(),t.b.clone(),std::iter::once(p).chain(inner).chain([q]).collect(),false).fitting();
        let c = Curve::Traced(std::sync::Arc::new(piece.clone()));
        let on: Vec<(f64,V)> = through.iter().filter(|&&(x,_)| { let i = t.index_at(x); i >= a && i <= b })
            .filter_map(|&(_,v)| placed_on(&c,&piece,v,tol).map(|x| (x,v))).collect();
        let Curve::BSpline(s) = fitted_smooth(&piece,tol,&on,&[])? else { return None };
        // (a piece of few points is of a lower degree: the same curve as a cubic)
        let s = if s.degree < 3 { s.elevated(3-s.degree).ok()? } else { (*s).clone() };
        joined = Some(match joined { None => s,Some(j) => j.joined(&s,tol.length())? });
    }
    Some(Curve::BSpline(std::sync::Arc::new(joined?)))
}

/// An open traced curve as a cubic B-spline through its points (on both surfaces already) by chord
/// length — its own parameter has a kink at every point, which its derivative, a difference of two
/// projections, reads through the surfaces' noise — each gap's middle projected and the curve
/// refined where it passes further than `tol` from it, and then where it passes further than
/// `4 tol` (the trace's own) from either surface between its points, or, beside a point of the trace
/// that stands farther off (a touch it was carried to, #711), than that point does; `None` where no
/// refinement comes within both. Its derivative is then its own exactly: what an integral along it
/// and a face's curve in its parameters need. Each refinement projects one point a gap, never the
/// whole curve again. An end `eased` is read there as it is eased.
fn fitted_smooth(t: &super::geom::Traced,tol: Tol,through: &[(f64,V)],eased: &[Eased]) -> Option<Curve> {
    if t.closed || t.pts.len() < 2 { return None }
    // Interpolated from every eighth traced point to begin with, a gap between two interpolated
    // points split at its middle where the fit misses the traced curve there by more than `tol`:
    // a traced point in it, or the traced curve's middle of a step, farther from the fit (the fit's
    // own points projected onto both surfaces read a sheet's numerical foot, whose noise is near
    // `tol`, and never settle; for that noise a gap is split to an eighth of a step and no
    // further).  A curve with a knot at every traced
    // point is as many knots as the trace took steps, and a mesh puts several points in every span.
    // Neighbouring gaps are kept within twice each other's steps: an interpolating cubic through
    // points crowded beside sparse ones loops away from the curve between them, and passes near
    // every point it was checked at while doing so.
    const STRIDE: usize = 8;
    let last = t.pts.len()-1;
    // (a point it must pass through takes the place of a regular one within half a stride of it,
    // which beside it would leave a gap the grading spreads)
    // (`through` gives the curve's parameters, and the fit reads by the points' indices: the trace's
    // parameter runs evenly along it, not one a point, `Traced::index_at`)
    let through: Vec<(f64,V)> = through.iter().map(|&(x,p)| (t.index_at(x),p)).collect();
    let must: Vec<(f64,V)> = through.iter().copied().filter(|&(x,_)| x > 0. && x < last as f64).collect();
    // every eighth step's length apart, by length along the trace and not by count: a trace takes
    // small steps where it starts from a seed, and points crowded there beside a stride of full
    // steps make the interpolation hook back at the curve's end
    let lengths: Vec<f64> = t.pts.windows(2).map(|w| crate::util::space::distance(w[0],w[1])).collect();
    let mut sorted = lengths.clone();
    let median = *sorted.select_nth_unstable_by(lengths.len()/2,f64::total_cmp).1;
    let stride = STRIDE as f64*median;
    let mut regular = vec![0.];
    let mut since = 0.;
    for (i,l) in lengths.iter().enumerate().take(last.saturating_sub(1)) {
        since += l;
        if since >= stride { regular.push((i+1) as f64); since = 0.; }
    }
    // the last point, the regular one before it given up where it would leave a gap under half a stride
    if regular.len() > 1 && lengths[*regular.last().unwrap() as usize..].iter().sum::<f64>() < stride/2. { regular.pop(); }
    regular.push(last as f64);
    // how far along the trace a (fractional) index is
    let mut along = vec![0.];
    for l in &lengths { along.push(along.last().unwrap()+l); }
    let length_at = |x: f64| { let i = (x.floor() as usize).min(last.saturating_sub(1)); along[i]+(x-i as f64)*lengths.get(i).copied().unwrap_or(0.) };
    // **an end gives way only to a vertex at its own place** (brep-bench's
    // singular/saddle-drum-cut-level-through-its-saddle): a march landing past a patch's edge ends
    // within its own slack (`16 tol` of the trace, read here to a quarter of that) past the edge's
    // crossing, the vertex a hair inside its last step that takes its place; an end anywhere else is
    // where the curve ends — a touch its branches leave, a vertex — and is kept beside one near
    // it. Given up to a grid seed a quarter of a step inside it, two branches of a saddle's
    // meeting with its tangent plane ended 0.013 short of the saddle, held there by no vertex, and
    // the face's cut through it did not close.
    let slack = tol.clear();
    let at_end = |x: f64,(m,p): (f64,V)| (m-x).abs() < 0.25 && distance(p,t.pts[x as usize]) <= slack;
    let mut at: Vec<f64> = regular.into_iter()
        .filter(|&x| must.iter().all(|&(m,p)| if x == 0. || x == last as f64 { !at_end(x,(m,p)) } else {
            (m-x).abs() >= STRIDE as f64/2. && (length_at(m)-length_at(x)).abs() >= stride/2. }))
        .chain(must.iter().map(|w| w.0)).collect();
    // (the gaps from an eased end each twice the one before, out to the trace's own step)
    for e in eased {
        let mut f = 0.25;
        while (e.part(f)-e.end).abs() < 1. { at.push(e.part(f)); f *= 2.; }
    }
    at.sort_by(f64::total_cmp);
    at.dedup_by(|x,y| (*x-*y).abs() < part::PARAM_SLACK);
    let between = std::cell::RefCell::new(through.iter().map(|&(x,p)| (x.to_bits(),p)).collect::<std::collections::BTreeMap<u64,V>>());
    let point = |x: f64| if x.fract() == 0. { t.pts[x as usize] } else {
        *between.borrow_mut().entry(x.to_bits()).or_insert_with(|| match eased.iter().find(|e| e.holds(x)) {
            Some(e) => e.point(x),
            None => t.at(t.parameter_at_index(x)),
        })
    };
    // a traced point where one stands near the middle, else the middle itself: a traced point
    // beside an end (a vertex the fit passes through, between two traced points) would crowd it
    let middle = |a: f64,b: f64| { let m = ((a+b)/2.).floor(); if b-a >= 2. && (m-a).min(b-m) >= (b-a)/4. { m } else { (a+b)/2. } };
    let debug = super::debug();
    // of the fits the trace's check accepted, the fewest gaps left off the surfaces, and the least
    // their farthest stood
    let (mut fewest,mut least) = (usize::MAX,f64::INFINITY);
    for round in 0..24 {
        let pts: Vec<V> = at.iter().map(|&x| point(x)).collect();
        let mut s = vec![0.];
        for w in pts.windows(2) { s.push(s.last().unwrap()+crate::util::space::distance(w[0],w[1])); }
        if !(*s.last().unwrap() > 0.) || s.windows(2).any(|w| !(w[1] > w[0])) { break }
        let Some(spline) = super::nurbs::interpolate(&pts,&s,3) else { break };
        let fit = Curve::BSpline(std::sync::Arc::new(spline));
        let mut split = vec![false;at.len()-1];
        for (k,w) in at.windows(2).enumerate() {
            let (a,b) = (w[0],w[1]);
            // the traced points inside, and the traced curve's middle of every step between them
            let inner: Vec<f64> = if b-a >= 1. {
                (a as usize..=b as usize).flat_map(|i| [i as f64,i as f64+0.5]).filter(|&x| x > a+0.125 && x < b-0.125).collect()
            } else { vec![(a+b)/2.] };
            let off = |x: f64| {
                let m = point(x);
                let guess = s[k]+(s[k+1]-s[k])*(x-a)/(b-a);
                crate::util::space::distance(super::geom::Curve::point(&fit,fit_near(&fit,m,guess)),m) > tol.length()
            };
            // a gap an eighth of a step wide misses by the traced curve's own noise, and is left
            split[k] = b-a > 0.125 && inner.into_iter().any(off);
        }
        let near = !split.contains(&true);
        // and once near every point of the trace, on both surfaces between its points, to the
        // trace's own `4 tol`: what an edge made from it is held to. A fit near every point it
        // was read at may still stray between them (one through a trace that cut a sharp rim's
        // turn ran 3.4e-6 off its fan), and a gap off the surfaces is split as one that misses
        // (its width no bar: the trace's noise is a quarter of this). Only while that brings
        // fewer off, or the farthest of them to half of what it was (a bend sharper than the rest of
        // its trace, a gap of it off ten times less each round and as many of them): a gap narrower
        // than the trace's noise lets the cubic wiggle between points crowded closer each split (a
        // chamfer's foot on a sheet, 1.4e-6 off in a gap a twentieth of a step wide, doubled its
        // strays every round), and there no fit is as near both as the trace
        let mut farthest = 0_f64;
        if near {
            // (a gap is on them as nearly as the points it passes through are: a trace carried to a
            // touch a few tolerances off a surface ends off it by as much, and no fit is nearer)
            let ends: Vec<f64> = pts.iter().map(|&p| off_both(&t.a,&t.b,p)).collect();
            for k in 0..split.len() {
                // (nor is one eased from a touch nearer than it crosses between two branches, `Eased`)
                let eased = eased.iter().filter(|e| e.holds(0.5*(at[k]+at[k+1]))).fold(0.,|m: f64,e| m.max(e.off));
                let held = tol.pad().max(ends[k]).max(ends[k+1]).max(eased);
                let off = [1.,2.,3.].map(|j| off_both(&t.a,&t.b,super::geom::Curve::point(&fit,s[k]+(s[k+1]-s[k])*j/4.)));
                split[k] = !off.iter().all(|&x| x <= held);
                if split[k] { farthest = off.into_iter().fold(farthest,|a,b| if a >= b { a } else { b }) }
            }
        }
        let missed = split.iter().filter(|&&x| x).count();
        if debug {
            eprintln!("brep: fit of a {} × {} trace, round {round}: {} of {} points, {missed} gaps \
                missed{}",t.a.kind(),t.b.kind(),at.len(),t.pts.len(),if near { " off the surfaces" } else { "" });
        }
        if missed == 0 { return Some(fit) }
        if near {
            if missed >= fewest && !(farthest <= 0.5*least) { break }
            (fewest,least) = (fewest.min(missed),least.min(farthest));
        }
        // graded: a gap more than twice a neighbour's length (as that neighbour will be) is split too
        loop {
            let width = |k: usize,split: &[bool]| { let w = s[k+1]-s[k]; if split[k] { w/2. } else { w } };
            let mut more = false;
            for k in 0..split.len() {
                // (a gap an eighth of a step wide is the traced curve's own noise, and never split)
                if split[k] || at[k+1]-at[k] <= 0.125 { continue }
                let w = width(k,&split);
                if (k > 0 && w > 2.*width(k-1,&split)) || (k+1 < split.len() && w > 2.*width(k+1,&split)) { split[k] = true; more = true; }
            }
            if !more { break }
        }
        let mut next = vec![at[0]];
        for (k,w) in at.windows(2).enumerate() {
            if split[k] { next.push(middle(w[0],w[1])); }
            next.push(w[1]);
        }
        at = next;
    }
    None
}

/// The parameter of the point of `c` nearest `p`, by Newton from `t`.
fn fit_near(c: &Curve,p: V,mut t: f64) -> f64 {
    for _ in 0..12 {
        let (x,d,dd) = c.d2(t);
        let e = sub(x,p);
        let f = dot(e,d);
        let df = dot(d,d)+dot(e,dd);
        if !(df.abs() > 0.) { break }
        let step = f/df;
        t -= step;
        if step.abs() <= part::SETTLED*(1.+t.abs()) { break }
    }
    t
}
