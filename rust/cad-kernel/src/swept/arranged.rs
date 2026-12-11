//! **A sweep's boundary sewn in its faces' own parameters** (#880 N6, docs/exact-sheets-plan.md).
//!
//! A road whose candidates are faces in coordinates of their own — the tool posed at the roll's
//! ends, in each face's parameters, and the sheets of the sweep, each over `[0, 1] × [a, b]` — knows
//! every curve where two of them meet before anything is arranged: a sheet's rims and rails by
//! construction, its cuts traced on the witness's equations, the tool's own edges posed. Each such
//! **meeting** is one curve in space with an **image** on every face it lies on. Its faces are
//! arranged each in its own parameters, a plane problem: the meetings' images crossed with one
//! another there, every crossing a **mark** on both curves, the marks on one curve within reach of
//! one another one vertex (so a vertex found on two faces is one), each curve cut at its marks, each
//! face's pieces walked into its cells, each cell kept where a point of it is not buried and turned
//! the way the tool is from it. The kept cells are sewn by the meetings' identity: a piece of a
//! curve bounds two faces, one walking it each way, or none — never found again in space.
//!
//! What a road gives (`Meeting`) and how a cell is read (`Keep`) are the road's; nothing here
//! knows a tool or a motion.

use std::collections::BTreeMap;
use std::sync::Arc;
use crate::geom::{Curve,Surface};
use crate::topo::{Brep,Coedge,EdgeCurve,Face,Pcurve};
use crate::V;
use crate::util::space::{add,sub,scale,dot,distance};
use crate::KernelError;

type Uv = [f64;2];
/// A candidate's face: `(candidate, face)`.
pub(crate) type Face2 = (usize,usize);

/// **A meeting's image on one of its faces**, in that face's parameters, as a function of the
/// meeting's own parameter: a segment, linear in it over the use's span (a sheet's rim or rail on
/// its own sheet); a candidate's own edge's pcurve (`edge` of the candidate, read as its coedge
/// reads it); or points at parameters of the curve, in order — which sewing reads as the pcurve
/// fitted through them (`Fitted`), its points the curve's to a quarter of the tolerance.
#[derive(Clone,Debug)]
pub(crate) enum Image { Line { a: Uv,b: Uv },Edge { edge: usize,pcurve: Pcurve },Samples(Vec<(f64,Uv)>),
    Fitted { samples: Vec<(f64,Uv)>,curve: Arc<Curve> } }

/// One face a meeting lies on, over `span` of the meeting's parameter.
#[derive(Clone,Debug)]
pub(crate) struct Use { pub face: Face2,pub span: [f64;2],pub image: Image }

/// **A curve where candidates meet**: its curve over `span`, the parameters its images are read at
/// to arrange them (each use's span's ends besides), and its uses. A curve one face alone holds
/// (a sheet's rim no other candidate stands on) is a meeting of one use: where it bounds, the
/// boundary is open, and said so. A meeting that is a `side` is its faces' own boundary by
/// construction, its images given by samples (a wall's fold, #1121 §1): a piece of it is on its
/// face as a rim, a rail or an edge is — on one face alone, not nowhere.
#[derive(Clone,Debug)]
pub(crate) struct Meeting { pub curve: Curve,pub span: [f64;2],pub ts: Vec<f64>,pub uses: Vec<Use>,pub name: String,pub side: bool }

/// **How a cell is read** at a point of it (its face, its parameters, its point): `Some(None)`
/// where it is off the boundary, `Some(Some(flip))` where it is the boundary — turned against its
/// face's outward normal where `flip` — and `None` where it is not read there.
pub(crate) type Keep<'a> = dyn Fn(Face2,&Face,Uv,V) -> Option<Option<bool>>+Sync+'a;

/// How near, in tolerances, two marks on one curve are one vertex, and an image's end lands on
/// another's curve: where two sheets touch along a curve (a wall on its face posed at the end, along
/// its rim) a cut beside them is traced to the square root of the tolerance times the curvature,
/// `√(tol R)`, and leaves the rim at a slant; read nearer, it crossed the rim twice, `1e-4` apart.
pub(crate) const SNAP: f64 = 1e4;
/// The points of a cell it is read at, each held to the first's reading.
const READS: usize = 3;
/// The most pairs of its points, one read on the boundary and one off, a cell read both ways gives
/// to heal it.
const PARTINGS: usize = 3;
/// The most times a span of a fitted pcurve is halved.
const HALVINGS: usize = 10;
/// How far, in tolerances, a chord between two points of a fitted image read in the arrangement
/// stands off the curve at most (each span halved, `HALVINGS` times at most, until it does not).
const SAG: f64 = 100.;

/// What went wrong, said with the point it went wrong at.
fn refused(why: String,at: V) -> KernelError { KernelError::failed(why).at(crate::Witness::Point(at)) }

/// A disjoint set over the marks.
struct Sets(Vec<usize>);
impl Sets {
    fn find(&mut self,mut i: usize) -> usize {
        while self.0[i] != i { self.0[i] = self.0[self.0[i]]; i = self.0[i] }
        i
    }
    fn join(&mut self,a: usize,b: usize) { let (a,b) = (self.find(a),self.find(b)); if a != b { self.0[a.max(b)] = a.min(b) } }
}

/// **A point on a meeting's curve**, where it is cut: the meeting, its parameter and its point.
#[derive(Clone,Copy,Debug)]
struct Mark { m: usize,t: f64,p: V }

/// One image's points on a face, in order of the curve's parameter: `(t, uv, point)`.
struct Line2 { m: usize,u: usize,pts: Vec<(f64,Uv,V)> }

impl Meeting {
    /// Its image `u`'s parameters at `t`, read off the image.
    fn uv(&self,u: usize,t: f64,candidates: &[Brep]) -> Uv {
        let us = &self.uses[u];
        match &us.image {
            Image::Line {a,b} => {
                let [s0,s1] = us.span;
                let f = if s1 > s0 { (t-s0)/(s1-s0) } else { 0. };
                [a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f]
            }
            Image::Edge {edge,pcurve} => {
                let c = &candidates[us.face.0];
                pcurve.at(t,&c.edges()[*edge],&c.faces()[us.face.1].surface,c.vertices())
            }
            Image::Samples(s) => sampled(s,t),
            Image::Fitted {curve,..} => { let p = curve.point(t.clamp(us.span[0].min(us.span[1]),us.span[0].max(us.span[1]))); [p[0],p[1]] }
        }
    }

    /// Its image on face `face`, where it has one over `t`: the use's index.
    pub(crate) fn use_on(&self,face: Face2,t: f64) -> Option<usize> {
        self.uses.iter().position(|us| us.face == face && t >= us.span[0].min(us.span[1]) && t <= us.span[0].max(us.span[1]))
    }

    /// Its image's parameters at `t` on face `face`, where it has one there.
    pub(crate) fn uv_on(&self,face: Face2,t: f64,candidates: &[Brep]) -> Option<Uv> {
        self.use_on(face,t).map(|u| self.uv(u,t,candidates))
    }
}

/// **Whether two points of face `face` are one in its parameters**: `a` and `b` apart by no more
/// than `reach` with each parameter counted at the surface's longer stretch there, `max(|Sᵤ|, |Sᵥ|)`
/// (a period apart counted as none). Space alone cannot say so where a face's map nearly folds — a
/// wall beside its edge of regression, where a span of the roll is a hair in space: two meetings
/// there a hair apart and a tenth of the roll apart are two, and are kept two (#880 N7).
pub(crate) fn one_in_parameters(surface: &Surface,a: Uv,b: Uv,reach: f64) -> bool {
    let periods = surface.periods();
    let mut d = [b[0]-a[0],b[1]-a[1]];
    for k in 0..2 { if let Some(p) = periods[k] { d[k] -= p*(d[k]/p).round() } }
    let (_,su,sv) = surface.d1([0.5*(a[0]+b[0]),0.5*(a[1]+b[1])]);
    let stretch = crate::util::space::norm(su).max(crate::util::space::norm(sv));
    d[0].abs().max(d[1].abs())*stretch <= reach
}

/// **Whether meetings `a` at `ta` and `b` at `tb` are one point on every face both lie on** there
/// (`one_in_parameters`) — the face they were found to meet on among them: two found one by their
/// nearest approach in space, or by an image's end within reach of the other's curve, may stand
/// far apart along that face where it folds back through its own rim (#1121).
fn agree(a: &Meeting,ta: f64,b: &Meeting,tb: f64,candidates: &[Brep],reach: f64) -> bool {
    a.uses.iter().all(|ua| {
        let (Some(x),Some(y)) = (a.uv_on(ua.face,ta,candidates),b.uv_on(ua.face,tb,candidates)) else { return true };
        one_in_parameters(&candidates[ua.face.0].faces()[ua.face.1].surface,x,y,reach)
    })
}

/// Samples `s` read at `t`, linearly between the two about it.
fn sampled(s: &[(f64,Uv)],t: f64) -> Uv {
    if s.len() == 1 || t <= s[0].0 { return s[0].1 }
    if t >= s[s.len()-1].0 { return s[s.len()-1].1 }
    let k = s.partition_point(|x| x.0 <= t).clamp(1,s.len()-1);
    let ((t0,a),(t1,b)) = (s[k-1],s[k]);
    let f = if t1 > t0 { (t-t0)/(t1-t0) } else { 0. };
    [a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f]
}

/// The parameter of curve `c` nearest `p`, from `t` within `span`, by Newton on `C'·(C − p)`.
fn foot(c: &Curve,span: [f64;2],mut t: f64,p: V) -> (f64,f64) {
    for _ in 0..24 {
        let (x,d,dd) = c.d2(t);
        let r = sub(x,p);
        let g = dot(d,r);
        let h = dot(d,d)+dot(dd,r);
        if !(h > 0.) { break }
        let next = (t-g/h).clamp(span[0],span[1]);
        let done = (next-t).abs() <= 1e-15*(1.+t.abs());
        t = next;
        if done { break }
    }
    (t,distance(c.point(t),p))
}

/// Where curves `a` and `b` come nearest, from `(ta, tb)`, by Gauss–Newton on `A(ta) − B(tb)`.
fn nearest(a: &Curve,sa: [f64;2],mut ta: f64,b: &Curve,sb: [f64;2],mut tb: f64) -> (f64,f64,f64) {
    for _ in 0..32 {
        let ((x,dx),(y,dy)) = (a.d1(ta),b.d1(tb));
        let r = sub(x,y);
        // the normal equations of [dx, −dy] [δa δb]ᵀ = −r
        let (m00,m01,m11) = (dot(dx,dx),-dot(dx,dy),dot(dy,dy));
        let (g0,g1) = (-dot(dx,r),dot(dy,r));
        let det = m00*m11-m01*m01;
        if !(det.abs() > 1e-300) { break }
        let (da,db) = ((g0*m11-g1*m01)/det,(m00*g1-m01*g0)/det);
        let (na,nb) = ((ta+da).clamp(sa[0],sa[1]),(tb+db).clamp(sb[0],sb[1]));
        let done = (na-ta).abs() <= 1e-15*(1.+ta.abs()) && (nb-tb).abs() <= 1e-15*(1.+tb.abs());
        ta = na; tb = nb;
        if done { break }
    }
    (ta,tb,distance(a.point(ta),b.point(tb)))
}

/// Where segments `p0 p1` and `q0 q1` cross, as their fractions; none where they are parallel or
/// do not reach one another.
fn crossing(p0: Uv,p1: Uv,q0: Uv,q1: Uv) -> Option<(f64,f64)> {
    let (d,e) = ([p1[0]-p0[0],p1[1]-p0[1]],[q1[0]-q0[0],q1[1]-q0[1]]);
    let den = d[0]*e[1]-d[1]*e[0];
    let scale2 = (d[0]*d[0]+d[1]*d[1])*(e[0]*e[0]+e[1]*e[1]);
    if !(den*den > 1e-24*scale2) { return None }
    let w = [q0[0]-p0[0],q0[1]-p0[1]];
    let (a,b) = ((w[0]*e[1]-w[1]*e[0])/den,(w[0]*d[1]-w[1]*d[0])/den);
    const SLACK: f64 = 1e-9;
    (a >= -SLACK && a <= 1.+SLACK && b >= -SLACK && b <= 1.+SLACK).then_some((a.clamp(0.,1.),b.clamp(0.,1.)))
}

/// Twice the signed area a closed polygon of parameters encloses (counter-clockwise positive).
fn area(pts: &[Uv]) -> f64 {
    let n = pts.len();
    (0..n).map(|i| { let (a,b) = (pts[i],pts[(i+1)%n]); a[0]*b[1]-a[1]*b[0] }).sum()
}

/// Whether `p` lies inside the polygons `rings` (by the parity of their crossings).
fn inside(rings: &[Vec<Uv>],p: Uv) -> bool {
    let mut odd = false;
    for r in rings {
        let n = r.len();
        for i in 0..n {
            let (a,b) = (r[i],r[(i+1)%n]);
            if (a[1] > p[1]) != (b[1] > p[1]) {
                let x = a[0]+(p[1]-a[1])*(b[0]-a[0])/(b[1]-a[1]);
                if x > p[0] { odd = !odd }
            }
        }
    }
    odd
}

/// Whether `p` lies inside the polygons `rings`, or within `eps` of one of their sides.
fn within(rings: &[Vec<Uv>],p: Uv,eps: f64) -> bool {
    if inside(rings,p) { return true }
    rings.iter().any(|r| (0..r.len()).any(|i| {
        let (a,b) = (r[i],r[(i+1)%r.len()]);
        let d = [b[0]-a[0],b[1]-a[1]];
        let l = d[0]*d[0]+d[1]*d[1];
        let f = if l > 0. { (((p[0]-a[0])*d[0]+(p[1]-a[1])*d[1])/l).clamp(0.,1.) } else { 0. };
        (a[0]+d[0]*f-p[0]).hypot(a[1]+d[1]*f-p[1]) <= eps
    }))
}

/// **Points well inside the region `rings` bounds** (an outer polygon and its holes): along lines
/// of constant `v` (or `u`, where it is the wider) across it, the middle of the widest stretch inside.
fn inner_points(rings: &[Vec<Uv>],all: bool) -> Vec<Uv> {
    let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
    for p in rings.iter().flatten() { for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } }
    let mut out = Vec::new();
    for axis in [1usize,0] {
        let other = 1-axis;
        for f in [0.5,0.3,0.7,0.15,0.85,0.4,0.6] {
            let c = lo[axis]+(hi[axis]-lo[axis])*f;
            let mut xs: Vec<f64> = Vec::new();
            for r in rings {
                let n = r.len();
                for i in 0..n {
                    let (a,b) = (r[i],r[(i+1)%n]);
                    if (a[axis] > c) != (b[axis] > c) { xs.push(a[other]+(c-a[axis])*(b[other]-a[other])/(b[axis]-a[axis])) }
                }
            }
            xs.sort_by(f64::total_cmp);
            let Some(w) = xs.chunks_exact(2).max_by(|x,y| (x[1]-x[0]).total_cmp(&(y[1]-y[0]))) else { continue };
            if !(w[1] > w[0]) { continue }
            let m = 0.5*(w[0]+w[1]);
            out.push(if axis == 1 { [m,c] } else { [c,m] });
        }
        if !all && out.len() >= READS { break }
    }
    out
}

/// **A pcurve fitted to a meeting's image on a surface** (`Image::Samples`): the C¹ cubic in the
/// curve's own parameter through the samples, its rates there the curve's carried onto the surface
/// (`(SᵀS)⁻¹ Sᵀ C'`), each span halved at its middle — the foot of the curve's point there from the
/// cubic's — while the cubic's point stands off the curve's by more than a quarter of `tol`.
fn fitted(surface: &Surface,c: &Curve,samples: &[(f64,Uv)],tol: f64) -> Option<Pcurve> {
    let rate = |t: f64,uv: Uv| -> Option<Uv> {
        let (_,su,sv) = surface.d1(uv);
        let d = c.d1(t).1;
        let (a,b,e) = (dot(su,su),dot(su,sv),dot(sv,sv));
        let det = a*e-b*b;
        if !(det.abs() > 1e-300) { return None }
        let (x,y) = (dot(su,d),dot(sv,d));
        Some([(x*e-y*b)/det,(a*y-b*x)/det])
    };
    let mut pts: Vec<(f64,Uv,Uv)> = Vec::new();
    for &(t,uv) in samples {
        if pts.last().is_some_and(|l| !(t > l.0)) { continue }
        pts.push((t,uv,rate(t,uv)?));
    }
    if pts.len() < 2 { return None }
    let hermite = |a: &(f64,Uv,Uv),b: &(f64,Uv,Uv),f: f64| -> Uv {
        let h = b.0-a.0;
        let (p1,p2) = ([a.1[0]+a.2[0]*h/3.,a.1[1]+a.2[1]*h/3.],[b.1[0]-b.2[0]*h/3.,b.1[1]-b.2[1]*h/3.]);
        let g = 1.-f;
        let w = [g*g*g,3.*g*g*f,3.*g*f*f,f*f*f];
        [0,1].map(|k| w[0]*a.1[k]+w[1]*p1[k]+w[2]*p2[k]+w[3]*b.1[k])
    };
    let mut halvings = vec![0usize;pts.len()];
    let mut i = 0;
    while i+1 < pts.len() {
        let (a,b) = (pts[i],pts[i+1]);
        let tm = 0.5*(a.0+b.0);
        let h = hermite(&a,&b,0.5);
        let x = c.point(tm);
        if distance(surface.point(h),x) <= 0.25*tol || halvings[i] >= HALVINGS { i += 1; continue }
        let uv = surface.foot_from(x,h)?;
        let n = halvings[i]+1;
        pts.insert(i+1,(tm,uv,rate(tm,uv)?));
        halvings[i] = n;
        halvings.insert(i+1,n);
    }
    let n = pts.len();
    let mut knots = vec![pts[0].0;4];
    for p in &pts[1..n-1] { knots.extend([p.0,p.0]) }
    knots.extend([pts[n-1].0;4]);
    let mut poles: Vec<V> = vec![[pts[0].1[0],pts[0].1[1],0.]];
    for w in pts.windows(2) {
        let h = w[1].0-w[0].0;
        poles.push([w[0].1[0]+w[0].2[0]*h/3.,w[0].1[1]+w[0].2[1]*h/3.,0.]);
        poles.push([w[1].1[0]-w[1].2[0]*h/3.,w[1].1[1]-w[1].2[1]*h/3.,0.]);
    }
    poles.push([pts[n-1].1[0],pts[n-1].1[1],0.]);
    let b = crate::nurbs::BSpline::new(3,knots,poles).ok()?;
    Some(Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(b)))))
}

/// A face's own loops as polygons in its parameters, each use read at `n` points.
fn rings_of(b: &Brep,f: &Face,n: usize) -> Vec<Vec<Uv>> {
    f.loops.iter().map(|l| {
        let mut ring = Vec::new();
        for c in l {
            let e = &b.edges()[c.edge.index()];
            for k in 0..n {
                let s = k as f64/n as f64;
                let t = if c.reversed { e.t[1]+(e.t[0]-e.t[1])*s } else { e.t[0]+(e.t[1]-e.t[0])*s };
                ring.push(c.pcurve.at(t,e,&f.surface,b.vertices()));
            }
        }
        ring
    }).collect()
}

/// **A half of a piece on a face**: the piece, the image's use, whether it runs the curve's way,
/// its vertices from and to, and its points in the face's parameters, from its first.
struct Half { piece: usize,forward: bool,from: usize,to: usize,pts: Vec<Uv> }

impl Half {
    /// Its parameters' length.
    fn length(&self) -> f64 { self.pts.windows(2).map(|w| (w[1][0]-w[0][0]).hypot(w[1][1]-w[0][1])).sum() }
    /// The way it leaves its first point, read where it has run `r` from it.
    fn way(&self,r: f64) -> f64 {
        let p0 = self.pts[0];
        let mut run = 0.;
        let mut at = self.pts[self.pts.len()-1];
        for w in self.pts.windows(2) {
            let l = (w[1][0]-w[0][0]).hypot(w[1][1]-w[0][1]);
            if run+l >= r && l > 0. {
                let f = (r-run)/l;
                at = [w[0][0]+(w[1][0]-w[0][0])*f,w[0][1]+(w[1][1]-w[0][1])*f];
                break
            }
            run += l;
        }
        (at[1]-p0[1]).atan2(at[0]-p0[0])
    }
}

/// **A piece of a meeting**: the meeting, its span of the curve, and its two vertices (marks' sets).
#[derive(Clone,Copy,Debug)]
struct Piece { m: usize,t: [f64;2],v: [usize;2] }

/// **What sewing gave** (`sewn`): the boundary closed, or — reading to heal — the cells read both
/// ways, each a face and two points of it, one read on the boundary and one off: a meeting not
/// given parts them (#880 N7).
pub(crate) enum Sewn { Closed(Brep),Parted(Vec<(Face2,Uv,Uv)>) }

/// **The boundary the kept cells of `candidates`' faces close** (see the module), `meetings` all
/// the curves where they meet, each cell read by `keep`; refused, with where, at a cell read two
/// ways (a meeting not given parts it), a piece bounding one kept face or three (the boundary open
/// or pinched there), or two kept faces walking it the same way.
pub(crate) fn sewn(candidates: &[Brep],meetings: &[Meeting],keep: &Keep,tol: f64,heal: bool) -> Result<Sewn,KernelError> {
    let clock = crate::util::clock::Instant::now();
    let snap = SNAP*tol;
    let faces: Vec<Face2> = candidates.iter().enumerate().flat_map(|(k,c)| (0..c.faces().len()).map(move |f| (k,f))).collect();
    let face_of = |f: Face2| &candidates[f.0].faces()[f.1];
    for &f in &faces {
        if face_of(f).loops.iter().flatten().any(|c| matches!(candidates[f.0].edges()[c.edge.index()].curve,EdgeCurve::Degenerate)) {
            return Err(KernelError::failed(format!("arranged: face {f:?} has a degenerate edge")))
        }
    }
    // each face's own loops, its parameter box and its periods
    let rings: Vec<Vec<Vec<Uv>>> = faces.iter().map(|&f| rings_of(&candidates[f.0],face_of(f),16)).collect();
    let domains: Vec<f64> = rings.iter().map(|r| {
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for p in r.iter().flatten() { for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } }
        (hi[0]-lo[0]).hypot(hi[1]-lo[1])
    }).collect();
    let index: BTreeMap<Face2,usize> = faces.iter().enumerate().map(|(i,&f)| (f,i)).collect();
    let boxes: Vec<(Uv,Uv)> = rings.iter().map(|r| {
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for p in r.iter().flatten() { for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]) } }
        (lo,hi)
    }).collect();
    // (an image on a surface with a period read on the face's own branch, each point beside the last)
    let branch = |fi: usize,uv: Uv,near: Option<Uv>| -> Uv {
        let periods = face_of(faces[fi]).surface.periods();
        let (lo,hi) = boxes[fi];
        let mut out = uv;
        for k in 0..2 {
            let Some(p) = periods[k] else { continue };
            let c = near.map_or(0.5*(lo[k]+hi[k]),|n| n[k]);
            out[k] = uv[k]-p*((uv[k]-c)/p).round();
        }
        out
    };
    for (fi,&f) in faces.iter().enumerate() {
        let periods = face_of(f).surface.periods();
        let (lo,hi) = boxes[fi];
        if (0..2).any(|k| periods[k].is_some_and(|p| hi[k]-lo[k] > 0.75*p)) {
            return Err(KernelError::failed(format!("arranged: face {f:?} runs round its surface's period")))
        }
    }
    // 0. each image given by points read as the pcurve fitted through them, on the face's branch:
    // where two meetings run beside each other a hair apart (a cut along the rim it folds onto, two
    // cuts about a witness's switch where their witnesses touch), the points of each, read linearly
    // between, stand a curve's sag off it, and the two read crossing where they do not (#1121)
    let owned: Vec<Meeting> = crate::util::par::indices(meetings.len(),|m| {
        let mut mt = meetings[m].clone();
        for us in mt.uses.iter_mut() {
            let Some(&fi) = index.get(&us.face) else { continue };
            let Image::Samples(s) = &us.image else { continue };
            let mut on: Vec<(f64,Uv)> = Vec::with_capacity(s.len());
            for &(t,uv) in s { let n = on.last().map(|x: &(f64,Uv)| x.1); on.push((t,branch(fi,uv,n))) }
            if let Some(Pcurve::Curve(curve)) = fitted(&face_of(faces[fi]).surface,&mt.curve,&on,tol) {
                us.image = Image::Fitted {samples:on,curve};
            }
        }
        mt
    });
    let meetings = &owned[..];
    if crate::timing() { eprintln!("arranged: {} images fitted by {:?}",meetings.iter().flat_map(|m| &m.uses).filter(|u| matches!(u.image,Image::Fitted {..})).count(),clock.elapsed()) }
    // 1. each image's points on its face: a fitted image's halved where the chord between two
    // stands off the curve by more than `SAG`
    let mut lines: Vec<Vec<Line2>> = (0..faces.len()).map(|_| Vec::new()).collect();
    let sag = SAG*tol;
    let made: Vec<Vec<(usize,Line2)>> = crate::util::par::indices(meetings.len(),|m| {
        let mt = &meetings[m];
        let mut out = Vec::new();
        for (u,us) in mt.uses.iter().enumerate() {
            let Some(&fi) = index.get(&us.face) else { continue };
            let [s0,s1] = us.span;
            let mut ts: Vec<f64> = match &us.image {
                Image::Samples(s) | Image::Fitted {samples:s,..} => s.iter().map(|x| x.0).collect(),
                _ => mt.ts.iter().copied().filter(|&t| t > s0 && t < s1).collect(),
            };
            ts.push(s0); ts.push(s1);
            ts.sort_by(f64::total_cmp);
            ts.dedup_by(|a,b| (*a-*b).abs() <= 1e-14*(1.+a.abs()));
            let mut pts: Vec<(f64,Uv,V)> = Vec::with_capacity(ts.len());
            for t in ts {
                let near = pts.last().map(|x: &(f64,Uv,V)| x.1);
                pts.push((t,branch(fi,mt.uv(u,t,candidates),near),mt.curve.point(t)));
            }
            if let Image::Fitted {..} = us.image {
                let surface = &face_of(faces[fi]).surface;
                let mut halvings = vec![0usize;pts.len()];
                let mut i = 0;
                while i+1 < pts.len() {
                    let (a,b) = (pts[i],pts[i+1]);
                    let tm = 0.5*(a.0+b.0);
                    let x = mt.curve.point(tm);
                    let chord = [0.5*(a.1[0]+b.1[0]),0.5*(a.1[1]+b.1[1])];
                    if halvings[i] >= HALVINGS || distance(surface.point(chord),x) <= sag { i += 1; continue }
                    let n = halvings[i]+1;
                    pts.insert(i+1,(tm,branch(fi,mt.uv(u,tm,candidates),Some(a.1)),x));
                    halvings[i] = n;
                    halvings.insert(i+1,n);
                }
            }
            out.push((fi,Line2 {m,u,pts}));
        }
        out
    });
    for (fi,l) in made.into_iter().flatten() { lines[fi].push(l) }
    if crate::timing() { eprintln!("arranged: {} points of images by {:?}",lines.iter().flatten().map(|l| l.pts.len()).sum::<usize>(),clock.elapsed()) }
    // 2. the marks: each curve's ends and its images' ends, and where two images cross on a face or
    // one ends on another's curve there
    let mut marks: Vec<Mark> = Vec::new();
    let mut joins: Vec<(usize,usize)> = Vec::new();
    for (m,mt) in meetings.iter().enumerate() {
        let mut at: Vec<f64> = vec![mt.span[0],mt.span[1]];
        for us in &mt.uses { at.extend(us.span) }
        at.sort_by(f64::total_cmp);
        at.dedup();
        for t in at { marks.push(Mark {m,t,p:mt.curve.point(t)}) }
    }
    let found: Vec<(Vec<Mark>,Vec<(usize,usize)>)> = crate::util::par::indices(faces.len(),|fi| {
        let ls = &lines[fi];
        let mut out: Vec<Mark> = Vec::new();
        let mut pairs: Vec<(usize,usize)> = Vec::new();
        if ls.len() < 2 { return (out,pairs) }
        // (crossings, through a grid over the face's parameters)
        let (lo,hi) = ls.iter().flat_map(|l| l.pts.iter()).fold(([f64::INFINITY;2],[f64::NEG_INFINITY;2]),|(mut lo,mut hi),p| {
            for k in 0..2 { lo[k] = lo[k].min(p.1[k]); hi[k] = hi[k].max(p.1[k]) }
            (lo,hi)
        });
        let cells = 64usize;
        let cell = [0,1].map(|k| ((hi[k]-lo[k])/cells as f64).max(1e-300));
        let at = |x: f64,k: usize| (((x-lo[k])/cell[k]).floor() as i64).clamp(0,cells as i64-1);
        let mut grid: BTreeMap<(i64,i64),Vec<(usize,usize)>> = BTreeMap::new();
        for (li,l) in ls.iter().enumerate() {
            for (k,w) in l.pts.windows(2).enumerate() {
                let (a,b) = (w[0].1,w[1].1);
                for x in at(a[0].min(b[0]),0)..=at(a[0].max(b[0]),0) {
                    for y in at(a[1].min(b[1]),1)..=at(a[1].max(b[1]),1) { grid.entry((x,y)).or_default().push((li,k)) }
                }
            }
        }
        let mut seen: std::collections::BTreeSet<(usize,usize,usize,usize)> = std::collections::BTreeSet::new();
        for list in grid.values() {
            for (i,&(la,ka)) in list.iter().enumerate() {
                for &(lb,kb) in &list[i+1..] {
                    let (x,y) = (&ls[la],&ls[lb]);
                    if x.m == y.m { continue }
                    let key = if la < lb { (la,ka,lb,kb) } else { (lb,kb,la,ka) };
                    if !seen.insert(key) { continue }
                    let (p,q) = ((x.pts[ka],x.pts[ka+1]),(y.pts[kb],y.pts[kb+1]));
                    let Some((fa,fb)) = crossing(p.0.1,p.1.1,q.0.1,q.1.1) else { continue };
                    let (ma,mb) = (&meetings[x.m],&meetings[y.m]);
                    let (ta,tb) = (p.0.0+(p.1.0-p.0.0)*fa,q.0.0+(q.1.0-q.0.0)*fb);
                    let (sa,sb) = (ma.uses[x.u].span,mb.uses[y.u].span);
                    let (ta,tb,d) = nearest(&ma.curve,sa,ta,&mb.curve,sb,tb);
                    // (the nearest points in space held one in this face's parameters too: where a
                    // sheet folds back through its own rim, the two curves' nearest approach in space
                    // can stand far along the face from where their images cross)
                    if d > snap || !agree(ma,ta,mb,tb,candidates,snap) { continue }
                    let n = out.len();
                    out.push(Mark {m:x.m,t:ta,p:ma.curve.point(ta)});
                    out.push(Mark {m:y.m,t:tb,p:mb.curve.point(tb)});
                    pairs.push((n,n+1));
                }
            }
        }
        // (an image's end on another's curve: where a cut lands on a rim, a rail or an edge)
        for (la,x) in ls.iter().enumerate() {
            for e in [x.pts[0],x.pts[x.pts.len()-1]] {
                for (lb,y) in ls.iter().enumerate() {
                    if lb == la || y.m == x.m { continue }
                    // (the nearest point of its points' polygon, within a tenth of that span's length
                    // of the curve's)
                    let (mut best,mut bt,mut reach) = (f64::INFINITY,y.pts[0].0,0.);
                    for w in y.pts.windows(2) {
                        let (a,b) = (w[0].2,w[1].2);
                        let d = sub(b,a);
                        let l = dot(d,d);
                        let f = if l > 0. { (dot(sub(e.2,a),d)/l).clamp(0.,1.) } else { 0. };
                        let dist = distance(add(a,scale(d,f)),e.2);
                        if dist < best { best = dist; bt = w[0].0+(w[1].0-w[0].0)*f; reach = l.sqrt() }
                    }
                    if best > 4.*snap+0.1*reach { continue }
                    let my = &meetings[y.m];
                    let (t,d) = foot(&my.curve,my.uses[y.u].span,bt,e.2);
                    // (one in the face's own parameters as well as in space: where a sheet folds
                    // back through its own rim — a wall beside its edge of regression — a cut's end
                    // at an instant of the wall stands a hair from the rim at another)
                    if d > snap || !agree(&meetings[x.m],e.0,my,t,candidates,snap) { continue }
                    let n = out.len();
                    out.push(Mark {m:x.m,t:e.0,p:e.2});
                    out.push(Mark {m:y.m,t,p:my.curve.point(t)});
                    pairs.push((n,n+1));
                }
            }
        }
        (out,pairs)
    });
    for (ms,ps) in found {
        let base = marks.len();
        marks.extend(ms);
        joins.extend(ps.into_iter().map(|(a,b)| (base+a,base+b)));
    }
    // 3. the vertices: marks joined by a crossing, and marks on one curve within reach of each other
    let mut sets = Sets((0..marks.len()).collect());
    for (a,b) in joins { sets.join(a,b) }
    let mut on: Vec<Vec<usize>> = vec![Vec::new();meetings.len()];
    for (i,mk) in marks.iter().enumerate() { on[mk.m].push(i) }
    for list in on.iter_mut() {
        list.sort_by(|&a,&b| marks[a].t.total_cmp(&marks[b].t));
        for w in list.windows(2) { if distance(marks[w[0]].p,marks[w[1]].p) <= snap { sets.join(w[0],w[1]) } }
        // (a closed curve's ends, one point)
        if let (Some(&a),Some(&b)) = (list.first(),list.last()) { if distance(marks[a].p,marks[b].p) <= snap { sets.join(a,b) } }
    }
    let roots: Vec<usize> = (0..marks.len()).map(|i| sets.find(i)).collect();
    let mut members: BTreeMap<usize,Vec<V>> = BTreeMap::new();
    for (i,&r) in roots.iter().enumerate() { members.entry(r).or_default().push(marks[i].p) }
    // 4. the pieces: each curve cut at its marks
    let mut pieces: Vec<Piece> = Vec::new();
    for (m,list) in on.iter().enumerate() {
        let mut cuts: Vec<(f64,usize)> = Vec::new();
        for &i in list {
            let (t,r) = (marks[i].t,roots[i]);
            match cuts.last_mut() {
                Some(last) if last.1 == r && distance(meetings[m].curve.point(last.0),marks[i].p) <= snap => {}
                _ => cuts.push((t,r)),
            }
        }
        for w in cuts.windows(2) {
            let (a,b) = (w[0],w[1]);
            if !(b.0 > a.0) { continue }
            let c = &meetings[m].curve;
            if a.1 == b.1 && distance(c.point(a.0),c.point(0.5*(a.0+b.0))) <= snap { continue }
            pieces.push(Piece {m,t:[a.0,b.0],v:[a.1,b.1]});
        }
    }
    if crate::timing() { eprintln!("arranged: {} meetings, {} marks, {} vertices, {} pieces by {:?}",meetings.len(),marks.len(),members.len(),pieces.len(),clock.elapsed()) }
    // 5. where each piece is: on each face it has an image within (a candidate's own side, its
    // rim, rail or edge, on it whatever else holds it); and where it is not on two faces nor a side
    // of one, nowhere — a cut run on past the face its partner is (its witness's face posed, carried
    // on past a smooth edge, the cut with the face beyond beside it, a sliver between the two)
    let present: Vec<Vec<(usize,usize)>> = crate::util::par::indices(pieces.len(),|pi| {
        let p = pieces[pi];
        let mt = &meetings[p.m];
        let mid = 0.5*(p.t[0]+p.t[1]);
        let on: Vec<(usize,usize)> = mt.uses.iter().enumerate().filter(|(_,u)| u.span[0] <= mid && u.span[1] >= mid)
            .filter_map(|(u,us)| {
                let fi = *index.get(&us.face)?;
                if let Image::Samples(_) | Image::Fitted {..} = us.image {
                    if !within(&rings[fi],branch(fi,mt.uv(u,mid,candidates),None),1e-9*domains[fi]) { return None }
                }
                Some((u,fi))
            }).collect();
        let side = !on.is_empty() && mt.side || on.iter().any(|&(u,_)| !matches!(mt.uses[u].image,Image::Samples(_) | Image::Fitted {..}));
        if side || on.len() >= 2 { on } else { Vec::new() }
    });
    // 6. each face's halves, cycles and cells, each cell read
    struct Arranged { halves: Vec<Half>,cell_of: Vec<Option<usize>>,cells: Vec<(Vec<usize>,Option<bool>)>,uses: Vec<(usize,usize)>,
        out: BTreeMap<usize,Vec<usize>>,parted: Vec<(Uv,Uv)>,ons: Vec<Vec<Uv>> }
    let arranged: Vec<Result<Arranged,KernelError>> = crate::util::par::indices(faces.len(),|fi| {
        let f2 = faces[fi];
        let face = face_of(f2);
        let mut halves: Vec<Half> = Vec::new();
        let mut uses: Vec<(usize,usize)> = Vec::new();
        for (pi,p) in pieces.iter().enumerate() {
            let mt = &meetings[p.m];
            let holding: Vec<usize> = present[pi].iter().filter(|x| x.1 == fi).map(|x| x.0).collect();
            let Some(&u) = holding.first() else { continue };
            if holding.len() > 1 {
                return Err(refused(format!("arranged: {} lies on face {f2:?} twice",mt.name),mt.curve.point(0.5*(p.t[0]+p.t[1]))))
            }
            let line = lines[fi].iter().find(|l| l.m == p.m && l.u == u).expect("an image's points");
            let mut pts: Vec<Uv> = vec![branch(fi,mt.uv(u,p.t[0],candidates),line.pts.first().map(|x| x.1))];
            for x in &line.pts { if x.0 > p.t[0] && x.0 < p.t[1] { pts.push(x.1) } }
            pts.push(branch(fi,mt.uv(u,p.t[1],candidates),pts.last().copied()));
            uses.push((pi,u));
            let back: Vec<Uv> = pts.iter().rev().copied().collect();
            halves.push(Half {piece:pi,forward:true,from:p.v[0],to:p.v[1],pts});
            halves.push(Half {piece:pi,forward:false,from:p.v[1],to:p.v[0],pts:back});
        }
        // the halves leaving each vertex, by the way they leave it, counter-clockwise
        let mut out: BTreeMap<usize,Vec<usize>> = BTreeMap::new();
        for (h,x) in halves.iter().enumerate() { out.entry(x.from).or_default().push(h) }
        for list in out.values_mut() {
            let r = 0.5*list.iter().map(|&h| halves[h].length()).fold(f64::INFINITY,f64::min);
            let mut keyed: Vec<(f64,usize)> = list.iter().map(|&h| (halves[h].way(r),h)).collect();
            keyed.sort_by(|a,b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            *list = keyed.into_iter().map(|x| x.1).collect();
        }
        let twin = |h: usize| h^1;
        // each half's next: at its end, the half leaving there just clockwise of its twin
        let next = |h: usize| -> usize {
            let list = &out[&halves[h].to];
            let i = list.iter().position(|&x| x == twin(h)).expect("a half's twin leaves its end");
            list[(i+list.len()-1)%list.len()]
        };
        let mut cycle_of = vec![usize::MAX;halves.len()];
        let mut cycles: Vec<Vec<usize>> = Vec::new();
        for h0 in 0..halves.len() {
            if cycle_of[h0] != usize::MAX { continue }
            let mut c = Vec::new();
            let mut h = h0;
            while cycle_of[h] == usize::MAX {
                cycle_of[h] = cycles.len();
                c.push(h);
                h = next(h);
                if c.len() > halves.len() { break }
            }
            cycles.push(c);
        }
        let ring = |c: &[usize]| -> Vec<Uv> { c.iter().flat_map(|&h| halves[h].pts[..halves[h].pts.len()-1].iter().copied()).collect() };
        let rings_c: Vec<Vec<Uv>> = cycles.iter().map(|c| ring(c)).collect();
        let areas: Vec<f64> = rings_c.iter().map(|r| area(r)).collect();
        // (the connected parts of the face's graph, by vertex)
        let mut parts = Sets((0..halves.len()).collect());
        for h in 0..halves.len() { parts.join(h,twin(h)); parts.join(h,next(h)) }
        let part_of: Vec<usize> = (0..cycles.len()).map(|c| parts.find(cycles[c][0])).collect();
        // each cycle bounding a cell counter-clockwise, and each cycle clockwise the hole of the
        // least such cycle of another part about it, if any
        let mut cells: Vec<(Vec<usize>,Option<bool>)> = Vec::new();
        let mut cell_of_cycle: Vec<Option<usize>> = vec![None;cycles.len()];
        // (a cycle enclosing nothing, a piece hanging into a cell walked both ways, is no cell)
        let least = 1e-12*domains[fi]*domains[fi];
        for c in 0..cycles.len() {
            if areas[c] > least { cell_of_cycle[c] = Some(cells.len()); cells.push((vec![c],None)) }
        }
        for c in 0..cycles.len() {
            if areas[c] > least { continue }
            let h = cycles[c][0];
            let pts = &halves[h].pts;
            let probe = if pts.len() > 2 { pts[pts.len()/2] } else { [0.5*(pts[0][0]+pts[1][0]),0.5*(pts[0][1]+pts[1][1])] };
            let about = (0..cycles.len()).filter(|&d| areas[d] > least && part_of[d] != part_of[c] && inside(std::slice::from_ref(&rings_c[d]),probe))
                .min_by(|&a,&b| areas[a].total_cmp(&areas[b]));
            if let Some(d) = about { let cell = cell_of_cycle[d].unwrap(); cells[cell].0.push(c); cell_of_cycle[c] = Some(cell) }
        }
        // each cell read where it lies in the face, at points well inside it: **off the boundary
        // where any of them is** — a cell of the boundary lies on the tool at its own instant at
        // every point, where a cell off it reads so only away from its edges (a wall's corner past its
        // strip's end, 6 µm across, read on the tool within `ON_CURVE` tolerances of the rail) —
        // and else the boundary turned one way at all of them, or refused with the two that part
        let narrate = |cell: &(Vec<usize>,Option<bool>),ci: usize,said: &str| {
            use std::fmt::Write;
            let mut out = String::new();
            let _ = writeln!(out,"arranged: face {f2:?} ({}) cell {ci}: {} cycles, {said}",face.surface.kind(),cell.0.len());
            for &c in &cell.0 {
                let _ = writeln!(out,"arranged:   cycle {c} (area {:.3e}):",areas[c]);
                for &h in &cycles[c] {
                    let x = &halves[h];
                    let pc = &pieces[x.piece];
                    let _ = writeln!(out,"arranged:     {} over {:?} {} from {:?} to {:?}",meetings[pc.m].name,pc.t,if x.forward { "forward" } else { "back" },x.pts[0],x.pts[x.pts.len()-1]);
                }
            }
            for l in &lines[fi] {
                let mt = &meetings[l.m];
                let _ = writeln!(out,"arranged:   image of {} over {:?} from {:?} to {:?}",mt.name,mt.uses[l.u].span,l.pts[0].1,l.pts[l.pts.len()-1].1);
            }
            eprint!("{out}");
        };
        let mut parted: Vec<(Uv,Uv)> = Vec::new();
        let mut cell_ons: Vec<Vec<Uv>> = vec![Vec::new();cells.len()];
        for (ci,cell) in cells.iter_mut().enumerate() {
            let polys: Vec<Vec<Uv>> = cell.0.iter().map(|&c| rings_c[c].clone()).collect();
            let points = inner_points(&polys,heal);
            let mut said: Option<(V,Option<bool>)> = None;
            let mut read = 0;
            let mut outside = false;
            let mut tried: Vec<(Uv,Option<Option<bool>>)> = Vec::new();
            // (healing, every point read: those on the boundary and those off)
            let (mut ons,mut offs): (Vec<Uv>,Vec<Uv>) = (Vec::new(),Vec::new());
            for &uv in &points {
                if !inside(&rings[fi],uv) { outside = true; break }
                let p = face.surface.point(uv);
                let got = keep(f2,face,uv,p);
                tried.push((uv,got));
                let Some(here) = got else { continue };
                read += 1;
                if here.is_some() { ons.push(uv) } else { offs.push(uv) }
                match (said,here) {
                    (_,None) => { said = Some((p,None)); if !heal { break } }
                    (None,Some(_)) => said = Some((p,here)),
                    (Some((q,Some(there))),Some(h)) if there != h => {
                        if crate::debug() { narrate(cell,ci,&format!("read {there:?} at {q:?} and {here:?} at {p:?}")) }
                        return Err(refused(format!("arranged: a cell of face {f2:?} ({}) is the boundary turned one way at {q:?} and the other at {p:?}: \
                            a meeting not given parts them",face.surface.kind()),p))
                    }
                    _ => {}
                }
                if !heal && read >= READS { break }
            }
            if outside { cell.1 = None; continue }
            let Some((_,v)) = said else {
                if crate::debug() { narrate(cell,ci,&format!("read nowhere: {tried:?}")) }
                let at = polys.first().and_then(|r| r.first()).map_or([0.;3],|&uv| face.surface.point(uv));
                return Err(refused(format!("arranged: a cell {ci} of face {f2:?} ({}) is read nowhere",face.surface.kind()),at))
            };
            cell.1 = v;
            if v.is_some() { cell_ons[ci] = ons.clone() }
            // (a cell read both ways: each point off with the point on nearest it, a few)
            if heal && !ons.is_empty() {
                for &off in offs.iter().take(PARTINGS) {
                    let on = ons.iter().copied().min_by(|x,y| (x[0]-off[0]).hypot(x[1]-off[1]).total_cmp(&(y[0]-off[0]).hypot(y[1]-off[1]))).unwrap();
                    parted.push((on,off));
                }
                if crate::debug() { eprintln!("arranged: cell {ci} of {f2:?} ({}) read on at {} and off at {} of its points",face.surface.kind(),ons.len(),offs.len()) }
            }
        }
        let cell_of: Vec<Option<usize>> = (0..halves.len()).map(|h| cell_of_cycle[cycle_of[h]]).collect();
        Ok(Arranged {halves,cell_of,cells,uses,out,parted,ons:cell_ons})
    });
    let arranged: Vec<Arranged> = arranged.into_iter().collect::<Result<_,_>>()?;
    let mut parted: Vec<(Face2,Uv,Uv)> = arranged.iter().enumerate().flat_map(|(fi,a)| { let f = faces[fi]; a.parted.iter().map(move |&(x,y)| (f,x,y)) }).collect();
    if !parted.is_empty() && crate::timing() { eprintln!("arranged: {} cells read both ways by {:?}",parted.len(),clock.elapsed()) }
    if crate::timing() { eprintln!("arranged: cells read by {:?}: {} cells, {} kept",clock.elapsed(),arranged.iter().map(|a| a.cells.len()).sum::<usize>(),
        arranged.iter().map(|a| a.cells.iter().filter(|c| c.1.is_some()).count()).sum::<usize>()) }
    // 7. which pieces bound: on each face, a piece with one side kept (or both, turned the same way,
    // the face whole across it); each face's kept cells joined across the pieces they hold whole
    let mut bounding: Vec<Vec<(usize,bool)>> = vec![Vec::new();pieces.len()];
    let mut groups: Vec<Sets> = Vec::new();
    for (fi,a) in arranged.iter().enumerate() {
        let f2 = faces[fi];
        let mut g = Sets((0..a.cells.len()).collect());
        for (h,x) in a.halves.iter().enumerate().step_by(2) {
            let (l,r) = (a.cell_of[h],a.cell_of[h^1]);
            let kept = |c: Option<usize>| c.and_then(|c| a.cells[c].1);
            match (kept(l),kept(r)) {
                (Some(x0),Some(y0)) if x0 == y0 => g.join(l.unwrap(),r.unwrap()),
                (Some(_),Some(_)) if heal && !parted.is_empty() => {}
                (Some(_),Some(_)) => {
                    let p = &pieces[x.piece];
                    return Err(refused(format!("arranged: face {f2:?} is kept turned both ways across {}",meetings[p.m].name),meetings[p.m].curve.point(0.5*(p.t[0]+p.t[1]))))
                }
                (Some(flip),None) => {
                    // the left kept: walked forward where the face is not turned
                    let turned = face_of(f2).reversed != flip;
                    bounding[x.piece].push((fi,turned));
                }
                (None,Some(flip)) => {
                    let turned = face_of(f2).reversed != flip;
                    bounding[x.piece].push((fi,!turned));
                }
                (None,None) => {}
            }
        }
        groups.push(g);
    }
    // (each bounding piece bounds two faces, walked each way)
    let mut wrong: Vec<KernelError> = Vec::new();
    for (pi,b) in bounding.iter().enumerate() {
        if b.is_empty() { continue }
        let p = &pieces[pi];
        let at = meetings[p.m].curve.point(0.5*(p.t[0]+p.t[1]));
        let named = |b: &[(usize,bool)]| b.iter().map(|&(fi,w)| format!("{:?}{}",faces[fi],if w { " against" } else { "" })).collect::<Vec<_>>().join(", ");
        if b.len() != 2 {
            wrong.push(refused(format!("arranged: a piece of {} over {:?} bounds {} kept face{} ({}): the boundary {} there",meetings[p.m].name,p.t,b.len(),
                if b.len() == 1 { "" } else { "s" },named(b),if b.len() == 1 { "is open" } else { "pinches" }),at));
        }
        // (a face walks its piece forward where it keeps its left side unturned, or its right turned)
        else if b[0].1 == b[1].1 {
            wrong.push(refused(format!("arranged: the two faces kept beside a piece of {} over {:?} ({}) walk it the same way",meetings[p.m].name,p.t,named(b)),at));
        }
    }
    // (healing, a piece bounding one kept face or three is read against each kept cell beside it: a
    // cell kept up to a piece whose other side is not is buried beside it where the piece is — a
    // sliver beside a rail no point of the cell read, its cut seeded nowhere on the lattice — and
    // the piece's point and the cell's nearest point read on part it, #1121)
    if heal {
        for (pi,b) in bounding.iter().enumerate() {
            if b.is_empty() || b.len() == 2 { continue }
            let p = &pieces[pi];
            let mid = 0.5*(p.t[0]+p.t[1]);
            for &(u,fi) in &present[pi] {
                let a = &arranged[fi];
                let Some(h) = a.halves.iter().position(|x| x.piece == pi) else { continue };
                let uv = meetings[p.m].uv(u,mid,candidates);
                for c in [a.cell_of[h],a.cell_of[h^1]].into_iter().flatten() {
                    if a.cells[c].1.is_none() { continue }
                    let near = a.ons[c].iter().copied().min_by(|x,y| (x[0]-uv[0]).hypot(x[1]-uv[1]).total_cmp(&(y[0]-uv[0]).hypot(y[1]-uv[1])));
                    if let Some(on) = near { parted.push((faces[fi],on,uv)) }
                }
            }
        }
    }
    if heal && !parted.is_empty() { return Ok(Sewn::Parted(parted)) }
    if !wrong.is_empty() {
        if crate::debug() {
            for w in &wrong { eprintln!("{} at {:?}",w.msg,w.witness) }
            // (each open piece read a little to either side on each face holding it, against its
            // cells' readings there)
            let mut shown = 0;
            for (pi,b) in bounding.iter().enumerate() {
                if b.len() == 2 || b.is_empty() || shown >= 24 { continue }
                shown += 1;
                let p = pieces[pi];
                let mt = &meetings[p.m];
                let mid = 0.5*(p.t[0]+p.t[1]);
                eprintln!("arranged: open piece {pi} of {} over {:?}, at {:?}:",mt.name,p.t,mt.curve.point(mid));
                for &(u,fi) in &present[pi] {
                    let a = &arranged[fi];
                    let face = face_of(faces[fi]);
                    let h = a.halves.iter().position(|x| x.piece == pi && x.forward);
                    let cells = h.map(|h| (a.cell_of[h].map(|c| a.cells[c].1),a.cell_of[h^1].map(|c| a.cells[c].1)));
                    let (uv,d) = (mt.uv(u,mid,candidates),{
                        let (a0,b0) = (mt.uv(u,p.t[0]+0.45*(p.t[1]-p.t[0]),candidates),mt.uv(u,p.t[0]+0.55*(p.t[1]-p.t[0]),candidates));
                        [b0[0]-a0[0],b0[1]-a0[1]]
                    });
                    let (_,su,sv) = face.surface.d1(uv);
                    let sp = crate::util::space::norm(add(scale(su,d[0]),scale(sv,d[1]))).max(1e-300);
                    let reads: Vec<String> = [1e-4,1e-3,1e-2].iter().map(|&off| {
                        let k = off/sp;
                        let left = [uv[0]-d[1]*k,uv[1]+d[0]*k];
                        let right = [uv[0]+d[1]*k,uv[1]-d[0]*k];
                        let r = |x: Uv| keep(faces[fi],face,x,face.surface.point(x));
                        format!("{off:e}: left {:?} right {:?}",r(left),r(right))
                    }).collect();
                    eprintln!("arranged:   on {:?} ({}): cells left/right {cells:?}; read {}",faces[fi],face.surface.kind(),reads.join("; "));
                }
            }
        }
        return Err(wrong.swap_remove(0))
    }
    // 8. the solid: a vertex for each vertex used, an edge for each bounding piece, a face for each
    // face's kept cells joined, its loops walked along the pieces bounding them
    let mut ed = Brep::editor();
    let mut vertex: BTreeMap<usize,crate::topo::VertexId> = BTreeMap::new();
    let mut edge: BTreeMap<usize,crate::topo::EdgeId> = BTreeMap::new();
    for (pi,b) in bounding.iter().enumerate() {
        if b.is_empty() { continue }
        let p = pieces[pi];
        let v = p.v.map(|r| *vertex.entry(r).or_insert_with(|| {
            let pts = &members[&r];
            let mut c = [0.;3];
            for x in pts { c = add(c,*x) }
            let c = scale(c,1./pts.len() as f64);
            let far = pts.iter().copied().max_by(|a,b| distance(*a,c).total_cmp(&distance(*b,c))).unwrap_or(c);
            ed.vertex_merged(c,far)
        }));
        edge.insert(pi,ed.edge(EdgeCurve::Curve(meetings[p.m].curve.clone()),p.t,v));
    }
    // (each fitted image's pcurve, once)
    let mut pcurves: BTreeMap<(usize,usize),Option<Pcurve>> = BTreeMap::new();
    let mut built = 0usize;
    for (fi,a) in arranged.iter().enumerate() {
        let f2 = faces[fi];
        let face = face_of(f2);
        let group: Vec<usize> = (0..a.cells.len()).map(|c| groups[fi].find(c)).collect();
        let mut by_group: BTreeMap<usize,Vec<usize>> = BTreeMap::new();
        for (c,cell) in a.cells.iter().enumerate() { if cell.1.is_some() { by_group.entry(group[c]).or_default().push(c) } }
        for (root,_) in by_group {
            let flip = a.cells[root].1.unwrap();
            let reversed = face.reversed != flip;
            // the halves walking the group's boundary: its cells on their left, or on their right
            // where the face is turned
            let walks = |h: usize| -> bool {
                let x = &a.halves[h];
                if bounding[x.piece].is_empty() { return false }
                let side = if reversed { a.cell_of[h^1] } else { a.cell_of[h] };
                let other = if reversed { a.cell_of[h] } else { a.cell_of[h^1] };
                side.is_some_and(|c| a.cells[c].1.is_some() && group[c] == root) && !other.is_some_and(|c| a.cells[c].1.is_some() && group[c] == root)
            };
            let members: Vec<usize> = (0..a.halves.len()).filter(|&h| walks(h)).collect();
            let mut used = vec![false;a.halves.len()];
            let mut loops: Vec<(f64,Vec<Coedge>)> = Vec::new();
            for &h0 in &members {
                if used[h0] { continue }
                let mut lp: Vec<usize> = Vec::new();
                let mut h = h0;
                loop {
                    used[h] = true;
                    lp.push(h);
                    let list = &a.out[&a.halves[h].to];
                    let n = list.len();
                    let i = list.iter().position(|&x| x == h^1).expect("a half's twin leaves its end");
                    // clockwise from the twin where the cells are on the left, counter-clockwise where right
                    let step = |k: usize| if reversed { list[(i+k)%n] } else { list[(i+n-k%n)%n] };
                    let Some(nx) = (1..=n).map(step).find(|&x| walks(x)) else {
                        return Err(refused(format!("arranged: face {f2:?}'s boundary breaks"),face.surface.point(a.halves[h].pts[a.halves[h].pts.len()-1])))
                    };
                    if nx == h0 { break }
                    if used[nx] {
                        return Err(refused(format!("arranged: face {f2:?}'s boundary runs into itself"),face.surface.point(a.halves[nx].pts[0])))
                    }
                    h = nx;
                }
                let ring: Vec<Uv> = lp.iter().flat_map(|&h| a.halves[h].pts[..a.halves[h].pts.len()-1].iter().copied()).collect();
                let mut coedges = Vec::with_capacity(lp.len());
                for &h in &lp {
                    let x = &a.halves[h];
                    let p = pieces[x.piece];
                    let mt = &meetings[p.m];
                    let u = a.uses.iter().find(|&&(pi,_)| pi == x.piece).map(|x| x.1).expect("a piece's use on its face");
                    let us = &mt.uses[u];
                    let near = |t: f64| branch(fi,mt.uv(u,t,candidates),Some(x.pts[0]));
                    let pcurve = match &us.image {
                        Image::Line {..} => Pcurve::Line {a:mt.uv(u,p.t[0],candidates),b:mt.uv(u,p.t[1],candidates)},
                        Image::Edge {pcurve,..} => match pcurve {
                            Pcurve::Line {..} => Pcurve::Line {a:near(p.t[0]),b:near(p.t[1])},
                            Pcurve::Inverse {..} => Pcurve::Inverse {a:near(p.t[0]),b:near(p.t[1])},
                            Pcurve::Curve(c) => Pcurve::Curve(c.clone()),
                        },
                        Image::Fitted {curve,..} => Pcurve::Curve(curve.clone()),
                        Image::Samples(s) => {
                            let fit = pcurves.entry((p.m,u)).or_insert_with(|| {
                                built += 1;
                                let mut on: Vec<(f64,Uv)> = Vec::with_capacity(s.len());
                                for &(t,uv) in s { let n = on.last().map(|x: &(f64,Uv)| x.1); on.push((t,branch(fi,uv,n))) }
                                fitted(&face.surface,&mt.curve,&on,tol)
                            });
                            match fit {
                                Some(pc) => pc.clone(),
                                None => Pcurve::Inverse {a:near(p.t[0]),b:near(p.t[1])},
                            }
                        }
                    };
                    coedges.push(Coedge {edge:edge[&x.piece],reversed:!x.forward,pcurve});
                }
                loops.push((area(&ring).abs(),coedges));
            }
            if loops.is_empty() { continue }
            loops.sort_by(|a,b| b.0.total_cmp(&a.0));
            ed.face(Face {surface:face.surface.clone(),reversed,loops:loops.into_iter().map(|x| x.1).collect(),name:face.name.clone()});
        }
    }
    if crate::timing() { eprintln!("arranged: {} faces, {} edges sewn by {:?}, {built} pcurves fitted",ed.faces().len(),edge.len(),clock.elapsed()) }
    ed.check_topology()?;
    Ok(Sewn::Closed(crate::query::certify_shells(ed.finish())))
}
