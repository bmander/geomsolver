//! **A whole turn of any tool, by its shadow** (#880 Q1): under a turn about an axis, every point
//! of space moves round a circle about it, and over a whole turn the sweep holds each such circle
//! whole or not at all. So the sweep is the solid of revolution of the tool's **shadow** in a
//! half-plane through the axis — the set of `(ρ, z)` whose circle meets the tool — and is built in
//! that half-plane, with no surface met in space:
//!
//! 1. **Candidates** (`Meridian`): every curve of the half-plane the shadow's boundary may run along,
//!    each the image of something on the tool, exact. A face's contact (its points whose normal is
//!    square to the turn's velocity) — a plane's, a line (a hyperbola's arc, `ρ² = t² + k² (z −
//!    h)²`); a cylinder's or a cone's about an axis along the turn's, in a plane with it, or leaning
//!    to it (`turned::Contact`, read in closed form); a ball's great circle in the plane through the
//!    axis and its centre (a circle, and its mirror where the ball reaches across the axis); a face
//!    kept in itself (a plane square to the axis, a cylinder, a cone, a ball or a torus about it) its
//!    own meridian. A sharp edge's image — a line's hyperbola, a circle's (`turned::Rim`, an ellipse
//!    in `(ρ² + z², z)`), a level circle's horizontal stretch. Whatever has no closed form is the
//!    image of a curve in space (`Image`): any other edge's own, and a contact's found on the face
//!    (`contacts::face_contact`), its pieces fitted closer than two ends are told apart; each cut
//!    where it goes through the axis and where its image turns back. And the axis itself, where the tool
//!    reaches across it. A face's contact is read over the face alone: a line within a plane cut at
//!    its meetings with the face's edges, a round face's over the stretches of its surface's
//!    parameter its points lie in the face over.
//! 2. **Arranged**: each candidate split where another crosses it (found on its samples, then held
//!    to both exact curves by Newton) and where another one's end stands on it (a contact running
//!    into the sharp edge it ends on, the two tangent there, given by construction: the contact's end
//!    is the edge's point). Collinear straight pieces are united first, and a stretch that runs along
//!    another candidate is given up (`once`): the two halves of an edge that is its own mirror in a
//!    plane through the axis.
//! 3. **Kept by membership**: a piece of the arrangement is on the shadow's boundary exactly where
//!    the shadow lies on one side of it and not the other, read a hair to each side at its middle by
//!    the sweep's own membership (`member::Swept`, the turn over a whole turn); it is kept oriented
//!    with the shadow on its left. Pieces with the shadow on both sides or neither — a contact buried
//!    in the shadow, a stretch of the axis outside it, a candidate's own fold — fall away.
//! 4. **Linked and revolved**: the kept pieces are joined end to end into loops (where several meet
//!    at a point, the one turning most to the right), the counter-clockwise ones bounding regions and
//!    the clockwise ones their holes, and each region is turned once (`build::revolve`), its edges
//!    the candidates' exact curves: a line, a circle, a rational quadratic (`closed::meridian_arc`),
//!    a turned contact or rim (`turned::Turned`), and an image's fitted spline.
//!
//! What it returns is judged as every closed build is (`closed::judge`: its point location against
//! membership, its sense), and refused with the witness where it disagrees (`Unbuilt::Wrong`). It
//! takes no blank (#880 P1).
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::build::{Profile,ProfileEdge};
use crate::geom::{Curve,Frame,Surface};
use crate::query::{Located,Place};
use crate::topo::{Brep,EdgeCurve};
use crate::trajectory::{Screw,Trajectory,Twist};
use crate::turned::{Contact,Iv,Jet,Rim,Turned};
use crate::plane2::{add as add2,cross as cross2,dist,left,scale as scale2};
use crate::util::space::{add,cross,dot,lerp,norm,scale,sub,unit};
use super::closed::Unbuilt;
use super::member::{Solid,Swept};
use std::f64::consts::{PI,TAU};

type V = [f64;3];
type P = [f64;2];

/// How many points each curved candidate is sampled at, for its crossings with the others and its
/// stretches within its face.
const SAMPLES: usize = 160;
/// How far past a chord's ends, as a part of it, two chords are still read as crossing.
const SLACK: f64 = 1e-9;

/// **A candidate of the shadow's boundary**, in the half-plane `(ρ, z)` about the turn's axis.
enum Meridian {
    /// The straight stretch from `a` to `b` (its parameter from 0 to 1): a face kept in itself (a
    /// plane square to the axis, a cylinder or a cone about it), a level circle's stretch, a line's
    /// image where it runs straight, the axis.
    Segment { a: P,b: P },
    /// The image of the line `p + s e` over `span` of `s` (in the turn's frame, `e` unit): a
    /// hyperbola's arc, its throat (the line's point nearest the axis) at neither end inside.
    Line { p: V,e: V,span: [f64;2] },
    /// The circle `c + r (cos θ, sin θ)` over `span` of `θ`: a ball's great circle, a torus's tube.
    Circle { c: P,r: f64,span: [f64;2] },
    /// A cylinder's or a cone's contact, or a sharp circle, turned (`turned::Turned`, its frame the
    /// turn's).
    Turned(Turned),
    /// The image of any other curve: a sharp edge's, or a contact's that has no closed form.
    Image(Image),
}

/// **The image of a curve in space** over `span` of its parameter, `(ρ, z)` in the turn's frame `g`.
/// It is one curve with no corner: where the curve in space goes through the axis, and where its
/// image turns back on itself, it is cut (`Reader::image_of`).
#[derive(Clone)]
struct Image { curve: Curve,g: Frame,span: [f64;2] }

impl Image {
    fn at(&self,t: f64) -> (P,P) {
        let (x,d) = self.curve.d1(t);
        let (x,d) = (self.g.local(x),self.g.dir_local(d));
        let r = x[0].dhypot(x[1]);
        // (on the axis, where only an end of it is, it leaves the axis)
        let dr = if r > ON_AXIS*(1.+x[2].abs()) { (x[0]*d[0]+x[1]*d[1])/r } else {
            let out = d[0].dhypot(d[1]);
            if t-self.span[0] <= self.span[1]-t { out } else { -out }
        };
        ([r,x[2]],[dr,d[2]])
    }
}

/// How near the axis a point of an image is on it, whose distance has no rate there.
const ON_AXIS: f64 = 1e-9;

/// **A curve of the plane a shadow is arranged in** (step 1's candidates, read in the plane's own
/// coordinates): its span, its point and rate, and its samples — the polyline its crossings and
/// its clearance from the others are read on. A turn's meridians (`Meridian`) and a slide's
/// images (`through::Plan`) are arranged alike (`arranged`).
pub(super) trait Candidate {
    fn span(&self) -> [f64;2];
    /// Its point and its rate at `t`.
    fn at(&self,t: f64) -> (P,P);
    fn point(&self,t: f64) -> P { self.at(t).0 }
    /// How many stretches it is sampled in.
    fn sample_count(&self) -> usize;
    /// Its samples, `sample_count() + 1` evenly over its span, its two ends among them.
    fn samples(&self) -> Vec<(f64,P)> {
        let ([lo,hi],n) = (self.span(),self.sample_count());
        (0..=n).map(|k| { let t = lo+(hi-lo)*k as f64/n as f64; (t,self.point(t)) }).collect()
    }
    /// Whether the shadow is read on its left alone: the turn's axis, which has no right side.
    fn one_sided(&self) -> bool { false }
    /// The parameter of its point nearest `q`, near `t` (Gauss–Newton held to its span).
    fn nearest(&self,q: P,mut t: f64) -> f64 {
        let [lo,hi] = self.span();
        for _ in 0..40 {
            let (x,d) = self.at(t);
            let dd = d[0]*d[0]+d[1]*d[1];
            if !(dd > 0.) { break }
            let next = (t-((x[0]-q[0])*d[0]+(x[1]-q[1])*d[1])/dd).clamp(lo,hi);
            if (next-t).abs() <= 1e-15*(1.+t.abs()) { t = next; break }
            t = next;
        }
        t
    }
}

impl Candidate for Meridian {
    fn span(&self) -> [f64;2] {
        match self {
            Meridian::Segment {..} => [0.,1.],
            Meridian::Line {span,..} | Meridian::Circle {span,..} => *span,
            Meridian::Turned(t) => t.span,
            Meridian::Image(i) => i.span,
        }
    }
    fn at(&self,t: f64) -> (P,P) {
        match *self {
            Meridian::Segment {a,b} => ([a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])],[b[0]-a[0],b[1]-a[1]]),
            Meridian::Line {p,e,..} => {
                let x = add(p,scale(e,t));
                let r = x[0].dhypot(x[1]);
                let dr = if r > 0. { (x[0]*e[0]+x[1]*e[1])/r } else { e[0].dhypot(e[1]) };
                ([r,x[2]],[dr,e[2]])
            }
            Meridian::Circle {c,r,..} => {
                let (s,k) = t.dsin_cos();
                ([c[0]+r*k,c[1]+r*s],[-r*s,r*k])
            }
            Meridian::Turned(ref tu) => {
                let [r,z] = tu.source.meridian(Jet::<f64>::at(t));
                ([r.v,z.v],[r.d,z.d])
            }
            Meridian::Image(ref i) => i.at(t),
        }
    }
    /// `SAMPLES` (a segment's one).
    fn sample_count(&self) -> usize { if matches!(self,Meridian::Segment {..}) { 1 } else { SAMPLES } }
    fn one_sided(&self) -> bool { matches!(self,Meridian::Segment {a,b} if a[0] == 0. && b[0] == 0.) }
}

impl Meridian {
    /// Its stretch over `[t0, t1]`, from `a` to `b` (its ends as the arrangement placed them), as an
    /// edge of a profile in the half-plane `g`'s `x` and `z` span.
    fn edge(&self,[t0,t1]: [f64;2],a: P,b: P,g: &Frame,tol: f64) -> Result<ProfileEdge,KernelError> {
        let at = |r: f64,z: f64| g.at([r,0.,z]);
        let span = [t0.min(t1),t0.max(t1)];
        Ok(match *self {
            Meridian::Segment {..} => ProfileEdge::Line {a:at(a[0],a[1]),b:at(b[0],b[1])},
            // the hyperbola `ρ² = throat² + k² (z − height)²` (a line no level, along nor through the
            // axis: `Reader::line` made those segments)
            Meridian::Line {p,e,..} => super::closed::meridian_arc(&at,super::closed::meridian([0.;3],[0.,0.,1.],p,e),a,b)?,
            Meridian::Circle {c,r,..} => {
                let frame = Frame {o:at(c[0],c[1]),x:g.x,y:g.z,z:cross(g.x,g.z)};
                ProfileEdge::Arc {frame,r,span:Some(span)}
            }
            Meridian::Image(ref i) => {
                // (its ends the vertices, which it is within the arrangement's reach of)
                let read = |s: f64| if s <= 0. { at(a[0],a[1]) } else if s >= 1. { at(b[0],b[1]) } else {
                    let [r,z] = i.at(t0+(t1-t0)*s).0;
                    at(r,z)
                };
                match crate::nurbs::fit_curve(&read,3,8,FITTED*tol) {
                    Some((s,off)) if off <= tol => ProfileEdge::Spline(std::sync::Arc::new(s)),
                    _ => return Err(KernelError::failed("a curve of the shadow's boundary is not fitted")),
                }
            }
            Meridian::Turned(ref tu) => ProfileEdge::Exact(Turned::of(tu.frame,tu.source,span,tu.posed).curve()),
        })
    }
}

impl Meridian {
    /// The same curve over another span of its parameter.
    fn over(&self,span: [f64;2]) -> Meridian {
        match *self {
            Meridian::Segment {..} => { let (a,b) = (self.point(span[0]),self.point(span[1])); Meridian::Segment {a,b} }
            Meridian::Line {p,e,..} => Meridian::Line {p,e,span},
            Meridian::Circle {c,r,..} => Meridian::Circle {c,r,span},
            Meridian::Turned(ref t) => Meridian::Turned(Turned::of(t.frame,t.source,span,t.posed)),
            Meridian::Image(ref i) => Meridian::Image(Image {span,..i.clone()}),
        }
    }
}

/// Of the tolerance, how far a curve of the boundary that has no closed form is drawn off.
const FITTED: f64 = 1e-3;

/// How near two candidates' ends are one, for a tool of this size.
fn reach(size: f64) -> f64 { 1e-7*(1.+size) }

/// The stretches of `[a, b]` where `inside` holds, read at `samples + 1` places, each end found by
/// bisection between samples that differ.
pub(super) fn stretches(inside: &dyn Fn(f64) -> bool,[a,b]: [f64;2],samples: usize) -> Vec<[f64;2]> {
    let ts: Vec<f64> = (0..=samples).map(|k| a+(b-a)*k as f64/samples as f64).collect();
    let ins: Vec<bool> = ts.iter().map(|&t| inside(t)).collect();
    let edge = |lo: f64,hi: f64,lo_in: bool| {
        let (lo,hi) = crate::util::roots::bisect(lo,hi,|x,y| 0.5*(x+y),|x,y| y-x > 1e-15*(1.+x.abs()),|m| inside(m) == lo_in);
        0.5*(lo+hi)
    };
    let mut out = Vec::new();
    let mut start = ins[0].then_some(a);
    for k in 1..ts.len() {
        if ins[k] == ins[k-1] { continue }
        let at = edge(ts[k-1],ts[k],ins[k-1]);
        if ins[k] { start = Some(at) } else if let Some(s) = start.take() { out.push([s,at]) }
    }
    if let Some(s) = start { out.push([s,b]) }
    out
}

/// The stretches of `[a, b]` between the `cuts` (where `inside` may change) where it holds, each
/// read at its middle, those that run on merged.
fn between(inside: &dyn Fn(f64) -> bool,[a,b]: [f64;2],mut cuts: Vec<f64>) -> Vec<[f64;2]> {
    cuts.retain(|t| *t > a && *t < b);
    cuts.extend([a,b]);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|x,y| (*x-*y).abs() <= 1e-13*(1.+x.abs()));
    let mut out: Vec<[f64;2]> = Vec::new();
    for w in cuts.windows(2).filter(|w| inside(0.5*(w[0]+w[1]))) {
        match out.last_mut() { Some(last) if last[1] == w[0] => last[1] = w[1],_ => out.push([w[0],w[1]]) }
    }
    out
}

/// The cuts of `[w0, w1]` at `w` and the angles a half turn apart from it within: where a circle's
/// radius from the axis, or its height, is least or greatest.
fn folds(w: f64,[w0,w1]: [f64;2]) -> Vec<f64> {
    let mut cuts = vec![w0,w1];
    cuts.extend((-3..=3).map(|k| w+k as f64*PI).filter(|&c| c > w0 && c < w1));
    cuts.sort_by(f64::total_cmp);
    cuts
}

/// The parameters along the line `x0 + s d` (over `span`) where it meets the edges of the tool's
/// face `k` (all in a plane), in closed form (`query::curve_curve`: a line's crossing, a circle's
/// two); none where an edge is another curve (the stretches are then read on samples).
fn cuts_on_line(tool: &Brep,k: usize,x0: V,d: V,span: [f64;2],tol: f64) -> Option<Vec<f64>> {
    let line = Curve::Line {p:x0,d};
    let mut out = Vec::new();
    for c in tool.faces()[k].loops.iter().flatten() {
        let e = &tool.edges()[c.edge.index()];
        let EdgeCurve::Curve(curve) = &e.curve else { continue };
        out.extend(crate::query::curve_curve(&line,span,curve,e.t,tol)?.into_iter().map(|(s,_)| s));
    }
    Some(out)
}

/// The tool's points `x` whose image is read, each in the turn's frame `g`.
struct Reader<'a> { tool: &'a Brep,g: Frame,located: Located<'a>,twist: Twist,size: f64,eps: f64,tol: f64 }

impl Reader<'_> {
    fn image(&self,x: V) -> P { let l = self.g.local(x); [l[0].dhypot(l[1]),l[2]] }
    fn in_face(&self,k: usize,x: V) -> bool { self.located.face_place(k,x) != Place::Out }
    /// The line from `a` to `b` (in space) as candidates: split at its point nearest the axis where
    /// that falls inside it, and straight where it runs along the axis, level, or through the axis.
    fn line(&self,a: V,b: V,out: &mut Vec<Meridian>) {
        let (p,q) = (self.g.local(a),self.g.local(b));
        let len = norm(sub(q,p));
        if !(len > self.eps) { return }
        let e = scale(sub(q,p),1./len);
        let eh = e[0].dhypot(e[1]);
        let seg = |s0: f64,s1: f64,out: &mut Vec<Meridian>| {
            let m = Meridian::Line {p,e,span:[s0,s1]};
            out.push(Meridian::Segment {a:m.point(s0),b:m.point(s1)});
        };
        if eh <= 1e-12 { return seg(0.,len,out) }
        let s = -(p[0]*e[0]+p[1]*e[1])/(eh*eh);
        let throat = (p[0]+s*e[0]).dhypot(p[1]+s*e[1]);
        let straight = e[2].abs() <= 1e-12 || throat <= self.eps;
        let mut cuts = vec![0.];
        if s > self.eps && s < len-self.eps { cuts.push(s) }
        cuts.push(len);
        for w in cuts.windows(2) {
            if straight { seg(w[0],w[1],out) } else { out.push(Meridian::Line {p,e,span:[w[0],w[1]]}) }
        }
    }
    /// **The stretches of `[a, b]` over which the curve `x` (its point and its rate) lies in the face
    /// `k`**, each end within the span placed on the face's edge it crosses there: found by
    /// bisection on the face's point location, then held to the edge by Gauss–Newton on `x(t) =
    /// E(s)` (point location reads a point a tolerance off an edge as on it, so a bisected end
    /// stands up to that far past the face).
    fn within(&self,k: usize,x: &dyn Fn(f64) -> (V,V),[a,b]: [f64;2]) -> Vec<[f64;2]> {
        let mut out = stretches(&|t| self.in_face(k,x(t).0),[a,b],SAMPLES);
        for s in out.iter_mut() {
            for end in 0..2 {
                if s[end] == a || s[end] == b { continue }
                if let Some(t) = self.onto_edge(k,x,s[end],[a,b]) { s[end] = t }
            }
        }
        out.retain(|s| s[1] > s[0]);
        out
    }
    /// The parameter near `t` at which the curve `x` crosses an edge of face `k` (the edge nearest
    /// `x(t)`), held to `span`; none where Gauss–Newton does not close on it.
    fn onto_edge(&self,k: usize,x: &dyn Fn(f64) -> (V,V),t: f64,[lo,hi]: [f64;2]) -> Option<f64> {
        let p = x(t).0;
        let mut best: Option<(f64,&Curve,f64)> = None;
        for c in self.tool.faces()[k].loops.iter().flatten() {
            let e = &self.tool.edges()[c.edge.index()];
            let EdgeCurve::Curve(curve) = &e.curve else { continue };
            for i in 0..=64 {
                let s = e.t[0]+(e.t[1]-e.t[0])*i as f64/64.;
                let d = norm(sub(curve.point(s),p));
                if best.is_none_or(|b| d < b.0) { best = Some((d,curve,s)) }
            }
        }
        let (_,curve,mut s) = best?;
        let mut t = t;
        for _ in 0..60 {
            let ((xp,xd),(ep,ed,_)) = (x(t),curve.d2(s));
            let f = sub(xp,ep);
            if norm(f) <= 1e-13*(1.+norm(xp)) { return Some(t) }
            // [xd, −ed] (dt, ds) = −f, in least squares
            let (a11,a12,a22) = (dot(xd,xd),-dot(xd,ed),dot(ed,ed));
            let (b1,b2) = (-dot(xd,f),dot(ed,f));
            let det = a11*a22-a12*a12;
            if !(det.abs() > 0.) { return None }
            t = (t+(b1*a22-a12*b2)/det).clamp(lo,hi);
            s += (a11*b2-a12*b1)/det;
        }
        let ((xp,_),(ep,..)) = (x(t),curve.d2(s));
        (norm(sub(xp,ep)) <= self.eps).then_some(t)
    }
    /// The 3D line along the surface of face `k` from `a` to `b`, within the face.
    fn ruling(&self,k: usize,a: V,b: V,out: &mut Vec<Meridian>) {
        let d = sub(b,a);
        for [s0,s1] in self.within(k,&|s| (lerp(a,b,s),d),[0.,1.]) { self.line(lerp(a,b,s0),lerp(a,b,s1),out) }
    }
    /// **The image of a curve in space** over `span`, as candidates: cut where the curve goes through
    /// the axis, where it has a corner, and where its image stands still, turning back on itself (a
    /// curve that is its own mirror in a plane through the axis).
    fn image_of(&self,curve: &Curve,[a,b]: [f64;2],out: &mut Vec<Meridian>) {
        let n = 4*SAMPLES;
        let ts: Vec<f64> = (0..=n).map(|k| a+(b-a)*k as f64/n as f64).collect();
        let whole = Image {curve:curve.clone(),g:self.g,span:[a,b]};
        // the least of `f` about a sample no greater than its neighbours, by the golden section
        let least = |f: &dyn Fn(f64) -> f64| -> Vec<(f64,f64)> {
            let fs: Vec<f64> = ts.iter().map(|&t| f(t)).collect();
            (1..n).filter(|&k| fs[k] <= fs[k-1] && fs[k] <= fs[k+1]).map(|k| {
                let (mut lo,mut hi) = (ts[k-1],ts[k+1]);
                let part = 0.5*(5f64.sqrt()-1.);
                for _ in 0..90 {
                    let (x,y) = (hi-part*(hi-lo),lo+part*(hi-lo));
                    if f(x) <= f(y) { hi = y } else { lo = x }
                }
                let t = 0.5*(lo+hi);
                (t,f(t))
            }).collect()
        };
        let speed = |t: f64| { let d = whole.at(t).1; d[0].dhypot(d[1]) };
        let most = ts.iter().map(|&t| speed(t)).fold(0.,f64::max);
        let mut cuts = vec![a,b];
        cuts.extend(least(&|t| whole.at(t).0[0]).into_iter().filter(|x| x.1 <= 0.1*reach(self.size)).map(|x| x.0));
        cuts.extend(least(&speed).into_iter().filter(|x| x.1 <= 1e-6*most).map(|x| x.0));
        let h = 1e-9*(b-a);
        cuts.extend(curve.breaks([a,b]).into_iter().filter(|&t| {
            let (x,y) = (unit(curve.d1(t-h).1),unit(curve.d1(t+h).1));
            norm(sub(x,y)) > 1e-6
        }));
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x,y| (*x-*y).abs() <= 1e-7*(b-a));
        // (a cut beside an end is that end)
        if let Some(last) = cuts.last_mut() { *last = b }
        cuts[0] = a;
        for w in cuts.windows(2) { out.push(Meridian::Image(Image {span:[w[0],w[1]],..whole.clone()})) }
    }
    /// **The contact of face `k` found on the face**, whatever its surface (`contacts::face_contact`),
    /// each piece of it a curve fitted closer than two candidates' ends are told apart. None where
    /// all of the face is in contact.
    fn traced(&self,k: usize,out: &mut Vec<Meridian>) -> Result<(),Unbuilt> {
        use super::contacts::{face_contact_within,piece_curve,CELLS,Contact};
        let fine = reach(self.size);
        let at = self.any_point(k).unwrap_or(self.g.o);
        let pieces = match face_contact_within(self.tool,&self.located,k,&self.twist,fine,CELLS,1e-4*self.size) {
            Contact::Whole => return Err(Unbuilt::Curved {at}),
            Contact::Pieces(p) => p,
        };
        for p in &pieces {
            let long: f64 = p.points.windows(2).map(|w| norm(sub(w[1],w[0]))).sum();
            if long <= fine { continue }
            let curve = piece_curve(self.tool,&self.located,p,&self.twist,fine);
            let Some(curve @ Curve::BSpline(_)) = curve else { return Err(Unbuilt::failed("a piece of contact not fitted")) };
            let Curve::BSpline(ref s) = curve else { unreachable!() };
            self.image_of(&curve,s.domain(),out)
        }
        Ok(())
    }
    /// The distinct values the face `k`'s edges take of its surface's parameter `which` (each
    /// edge's at its middle: the meridian parameter of a face bounded by circles about its axis).
    fn bounds_of(&self,k: usize,which: usize) -> Vec<f64> {
        let face = &self.tool.faces()[k];
        let seams = face.seams();
        let mut out: Vec<f64> = face.loops.iter().flatten().filter(|c| !seams.contains(&c.edge)).map(|c| {
            let e = &self.tool.edges()[c.edge.index()];
            face.surface.inverse(e.point(0.5*(e.t[0]+e.t[1]),self.tool.vertices()))[which]
        }).collect();
        out.sort_by(f64::total_cmp);
        out.dedup_by(|x,y| (*x-*y).abs() <= 1e-9);
        out
    }
    /// A point of face `k` (its first edge's start), what a stretch of a face kept in itself is read
    /// at round its axis.
    fn any_point(&self,k: usize) -> Option<V> {
        let c = self.tool.faces()[k].loops.iter().flatten().next()?;
        Some(self.tool.vertices()[self.tool.ends(c)[0].index()].p)
    }
}

/// **Every candidate of the shadow's boundary**, read off the tool's B-rep (the module's step 1).
fn candidates(r: &Reader) -> Result<Vec<Meridian>,Unbuilt> {
    let (tool,g,eps) = (r.tool,r.g,r.eps);
    let mut out: Vec<Meridian> = Vec::new();
    // each sharp edge's image
    let uses = tool.uses();
    for (ei,e) in tool.edges().iter().enumerate() {
        let EdgeCurve::Curve(curve) = &e.curve else { continue };
        let faces: Vec<_> = uses[ei].iter().map(|u| u.face).collect();
        // a seam (one face on both sides) bounds nothing
        if faces.len() == 2 && faces[0] == faces[1] { continue }
        let mid = e.point(0.5*(e.t[0]+e.t[1]),tool.vertices());
        // a smooth edge (one normal across it) bounds nothing its faces' contacts do not
        if faces.len() == 2 {
            let n: Vec<Option<V>> = faces.iter().map(|&f| tool[f].outward(mid)).collect();
            if let (Some(a),Some(b)) = (n[0],n[1]) { if norm(cross(a,b)) <= 1e-9 && dot(a,b) > 0. { continue } }
        }
        match curve {
            Curve::Line {..} => r.line(e.point(e.t[0],tool.vertices()),e.point(e.t[1],tool.vertices()),&mut out),
            Curve::Circle(f,rad) => {
                let rad = rad.abs();
                let (o,x,y) = (g.local(f.o),g.dir_local(unit(f.x)),g.dir_local(unit(f.y)));
                let [w0,w1] = e.t;
                let n = cross(x,y);
                if n[0].dhypot(n[1]) <= 1e-12 {
                    // a level circle: the stretches of its height between its nearest and farthest
                    // points from the axis; a circle about the axis, a point
                    if o[0].dhypot(o[1]) <= eps { continue }
                    let cuts = folds((o[0]*y[0]+o[1]*y[1]).datan2(o[0]*x[0]+o[1]*x[1]),e.t);
                    let at = |w: f64| { let (s,c) = w.dsin_cos(); r.image(f.at([rad*c,rad*s,0.])) };
                    for c in cuts.windows(2) { out.push(Meridian::Segment {a:at(c[0]),b:at(c[1])}) }
                    continue
                }
                let rim = Rim {o,x,y,r:rad};
                if rim.simple(eps) { out.push(Meridian::Turned(Turned::rim(g,rim,[w0,w1]))); continue }
                // a circle reaching the axis turns into no ring
                let clear = crate::turned::pieces([0.,TAU],64).all(|[a,b]| {
                    let p = rim.point(Jet::at(Iv::new(a,b)));
                    (p[0].v*p[0].v+p[1].v*p[1].v).bounds().is_some_and(|[lo,_]| lo > eps*eps)
                });
                if !clear { r.image_of(curve,e.t,&mut out); continue }
                // its normal in the plane through the axis and its centre: its two halves turn into
                // one surface, each half's meridian the other's, folded where its height is least
                // and greatest
                for c in folds(y[2].datan2(x[2]),e.t).windows(2) { out.push(Meridian::Turned(Turned::rim(g,rim,[c[0],c[1]]))) }
            }
            // any other curve lying level (a leaning round face's rim cut level: an ellipse, a
            // conic's spline) turns within its plane: its height's stretches between its nearest
            // and farthest points from the axis
            curve => match level(curve,e.t,g,eps) {
                Some(cuts) => {
                    let at = |t: f64| r.image(curve.point(t));
                    for c in cuts.windows(2) { out.push(Meridian::Segment {a:at(c[0]),b:at(c[1])}) }
                }
                None => r.image_of(curve,e.t,&mut out),
            },
        }
    }
    // each face's contact, or the face itself where the turn keeps it in its surface
    for (k,face) in tool.faces().iter().enumerate() {
        let Some(at) = r.any_point(k) else { continue };
        match face.surface {
            Surface::Plane(f) => {
                let n = unit(f.z);
                let m = cross(n,g.z);
                if norm(m) <= 1e-12 {
                    // level: its own height, from the axis (where it holds the axis) out as far as
                    // its edges reach (their own stretches, exact, reach the rest)
                    let z0 = g.local(f.o)[2];
                    if r.in_face(k,g.at([0.,0.,z0])) {
                        let far = face.loops.iter().flatten().flat_map(|c| {
                            let e = &tool.edges()[c.edge.index()];
                            (0..=32).map(move |i| e.point(e.t[0]+(e.t[1]-e.t[0])*i as f64/32.,tool.vertices()))
                        }).map(|x| r.image(x)[0]).fold(0.,f64::max);
                        out.push(Meridian::Segment {a:[0.,z0],b:[far,z0]});
                    }
                    continue
                }
                // its contact: the line of its points in the plane through the axis square to `n × Z`
                let d = unit(cross(n,m));
                let x0 = add(g.o,scale(n,dot(sub(f.o,g.o),n)));
                let along = |s: f64| add(x0,scale(d,s));
                let span = { let (lo,hi) = tool.bounds(); let reach = 2.*(norm(sub(hi,lo))+norm(sub(x0,lo))); [-reach,reach] };
                let spans = match cuts_on_line(tool,k,x0,d,span,r.tol) {
                    Some(cuts) => between(&|s| r.in_face(k,along(s)),span,cuts),
                    None => r.within(k,&|s| (along(s),d),span),
                };
                for [s0,s1] in spans { r.line(along(s0),along(s1),&mut out) }
            }
            Surface::Cylinder(..) | Surface::Cone(..) => {
                let (f,rad,sa,ca) = match face.surface {
                    Surface::Cone(f,rad,half) => { let (s,c) = half.dsin_cos(); (f,rad,s,c) }
                    Surface::Cylinder(f,rad) => (f,rad.abs(),0.,1.),
                    _ => unreachable!(),
                };
                let a = unit(f.z);
                let (lo,hi) = super::closed::rulings_span(tool,k);
                // its two generators along `±w`, each within the face
                let both = |w: V,out: &mut Vec<Meridian>| for w in [w,scale(w,-1.)] {
                    let u = dot(w,f.y).datan2(dot(w,f.x));
                    r.ruling(k,face.surface.point([u,lo]),face.surface.point([u,hi]),out)
                };
                let np = cross(a,g.z);
                if norm(np) <= 1e-9 {
                    let ol = g.local(f.o);
                    if ol[0].dhypot(ol[1]) <= eps {
                        // about the axis: kept in itself, its meridian
                        out.push(Meridian::Segment {a:r.image(face.surface.point([0.,lo])),b:r.image(face.surface.point([0.,hi]))});
                    } else {
                        // along it: its generators in the plane through both axes
                        both(unit(sub(f.o,g.at([0.,0.,ol[2]]))),&mut out)
                    }
                    continue
                }
                if dot(unit(np),sub(f.o,g.o)).abs() <= eps {
                    // its axis in a plane with the turn's: its generators in that plane — where it
                    // crosses the turn's axis within the face, a ring there touches all round
                    if super::closed::foot_on(f.o,a,g.o,g.z).is_some_and(|v| v >= lo*ca-eps && v <= hi*ca+eps) { r.traced(k,&mut out)?; continue }
                    both(unit(cross(np,a)),&mut out);
                    continue
                }
                // leaning: its two contacts, read in closed form, over the stretches within the face
                // read a little past the face's span each way, so its ends are where it crosses the
                // face's edges (`within`), not where its rulings' span was sampled to reach
                let span = { let past = 0.02*(hi-lo); [lo-past,hi+past] };
                let sides = [1.,-1.].map(|side| {
                    let contact = Contact {o:g.local(f.o),a:g.dir_local(a),r:rad,sa,ca,side};
                    let held = crate::turned::pieces(span,64).all(|[x,y]| {
                        let (p,disc) = contact.point(Jet::at(Iv::new(x,y)));
                        disc.v.bounds().is_some_and(|[l,_]| l > 0.) && (p[0].v*p[0].v+p[1].v*p[1].v).bounds().is_some_and(|[l,_]| l > 0.)
                    });
                    held.then_some(contact)
                });
                let [Some(one),Some(other)] = sides else { r.traced(k,&mut out)?; continue };
                for contact in [one,other] {
                    let rated = |v: f64| { let p = contact.point(Jet::<f64>::at(v)).0; (g.at(p.map(|j| j.v)),g.dir(p.map(|j| j.d))) };
                    for s in r.within(k,&rated,span) {
                        out.push(Meridian::Turned(Turned::meridian(g,contact,s)))
                    }
                }
            }
            Surface::Sphere(f,rad) => {
                let rad = rad.abs();
                let m = g.local(f.o);
                let (rc,zc) = (m[0].dhypot(m[1]),m[2]);
                if rc <= eps {
                    // about the axis: kept in itself, its meridian over the latitudes it spans
                    let sign = dot(unit(f.z),g.z);
                    let mut vs = r.bounds_of(k,1);
                    if sign.abs() < 1.-1e-9 && !vs.is_empty() {
                        // (its edges stand anyhow, and their images part it)
                        out.push(Meridian::Circle {c:[0.,zc],r:rad,span:[-PI/2.,PI/2.]});
                        continue
                    }
                    vs.extend([-PI/2.,PI/2.]);
                    vs.sort_by(f64::total_cmp);
                    vs.dedup_by(|x,y| (*x-*y).abs() <= 1e-9);
                    let u = face.surface.inverse(at)[0];
                    for w in vs.windows(2) {
                        if !r.in_face(k,face.surface.point([u,0.5*(w[0]+w[1])])) { continue }
                        let span = if sign > 0. { [w[0],w[1]] } else { [-w[1],-w[0]] };
                        out.push(Meridian::Circle {c:[0.,zc],r:rad,span});
                    }
                    continue
                }
                // its great circle in the plane through the axis and its centre, within the face; a
                // part reaching across the axis is mirrored
                let h = [m[0]/rc,m[1]/rc,0.];
                let point = |t: f64| { let (s,c) = t.dsin_cos(); g.at([m[0]+rad*c*h[0],m[1]+rad*c*h[1],zc+rad*s]) };
                let flip = if rc < rad { let t = (-rc/rad).dacos(); vec![t,-t] } else { vec![] };
                let rated = |t: f64| { let (s,c) = t.dsin_cos(); (point(t),g.dir([-rad*s*h[0],-rad*s*h[1],rad*c])) };
                for [t0,t1] in r.within(k,&rated,[-PI,PI]) {
                    let mut cuts = vec![t0,t1];
                    cuts.extend(flip.iter().copied().filter(|&t| t > t0 && t < t1));
                    cuts.sort_by(f64::total_cmp);
                    for w in cuts.windows(2) {
                        let mid = 0.5*(w[0]+w[1]);
                        if rc+rad*mid.dcos() >= 0. { out.push(Meridian::Circle {c:[rc,zc],r:rad,span:[w[0],w[1]]}) }
                        else { out.push(Meridian::Circle {c:[-rc,zc],r:rad,span:[PI-w[1],PI-w[0]]}) }
                    }
                }
            }
            Surface::Torus(f,big,small) => {
                let m = g.local(f.o);
                let sign = dot(unit(f.z),g.z);
                if m[0].dhypot(m[1]) > eps || sign.abs() < 1.-1e-9 || small.abs() >= big.abs() { r.traced(k,&mut out)?; continue }
                // about the axis: kept in itself, its tube's circle over the stretches it spans
                let mut vs = r.bounds_of(k,1);
                if vs.is_empty() { vs = vec![-PI,PI] }
                let u = face.surface.inverse(at)[0];
                let n = vs.len();
                for i in 0..n {
                    let (v0,mut v1) = (vs[i],if n == 1 { vs[0]+TAU } else { vs[(i+1)%n] });
                    if v1 <= v0 { v1 += TAU }
                    if !r.in_face(k,face.surface.point([u,0.5*(v0+v1)])) { continue }
                    let span = if sign > 0. { [v0,v1] } else { [-v1,-v0] };
                    out.push(Meridian::Circle {c:[big.abs(),m[2]],r:small.abs(),span});
                }
            }
            _ => r.traced(k,&mut out)?,
        }
    }
    // the axis, over the heights the tool spans
    let zs: Vec<f64> = super::closed::corners_of(tool.bounds()).into_iter().map(|x| g.local(x)[2]).collect();
    let (zl,zh) = (zs.iter().copied().fold(f64::INFINITY,f64::min),zs.iter().copied().fold(f64::NEG_INFINITY,f64::max));
    out.push(Meridian::Segment {a:[0.,zh],b:[0.,zl]});
    Ok(once(united(out,eps),r.size))
}

/// **Every curve once**: where one candidate runs along another over a stretch, as the images of two
/// edges do that are each other's mirror in a plane through the axis, the later gives that up. Two
/// such would cross everywhere and nowhere, with no room between them to read the shadow in.
fn once(cands: Vec<Meridian>,size: f64) -> Vec<Meridian> {
    const LOOKS: usize = 48;
    let near = 2.*reach(size);
    let boxed = |s: &[(f64,P)]| s.iter().fold([[f64::INFINITY;2],[f64::NEG_INFINITY;2]],
        |[l,h],(_,p)| [[l[0].min(p[0]),l[1].min(p[1])],[h[0].max(p[0]),h[1].max(p[1])]]);
    let mut out: Vec<(Meridian,Vec<(f64,P)>,[P;2])> = Vec::new();
    let mut left: Vec<Meridian> = cands.into_iter().rev().collect();
    'next: while let Some(m) = left.pop() {
        let s = m.samples();
        let b = boxed(&s);
        for (o,os,ob) in out.iter().filter(|_| !matches!(m,Meridian::Segment {..})) {
            if (0..2).any(|k| b[0][k] > ob[1][k]+near || ob[0][k] > b[1][k]+near) { continue }
            let foot = |c: &Meridian,cs: &[(f64,P)],q: P| {
                let t = cs.iter().min_by(|x,y| dist(x.1,q).total_cmp(&dist(y.1,q))).unwrap().0;
                let t = c.nearest(q,t);
                (t,dist(c.point(t),q))
            };
            let [a,z] = m.span();
            let at = |k: usize| a+(z-a)*k as f64/LOOKS as f64;
            let on: Vec<bool> = (0..=LOOKS).map(|k| foot(o,os,m.point(at(k))).1 <= near).collect();
            // the first long run of it, out to the end of the one or the other
            let Some((k0,k1)) = on.iter().enumerate().filter(|(k,x)| **x && (*k == 0 || !on[k-1]))
                .map(|(k,_)| (k,k+on[k..].iter().take_while(|x| **x).count()-1)).find(|(k,l)| l-k >= 3) else { continue };
            let ends = o.span().map(|t| foot(&m,&s,o.point(t))).into_iter().filter(|e| e.1 <= near).map(|e| e.0);
            let ends: Vec<f64> = ends.collect();
            // (two that run together part at an end of one of them; any others only touch)
            // (between the last look that is on it and the first that is not)
            let to = |k: usize,off: Option<usize>| match off {
                None => Some(at(k)),
                Some(j) => {
                    let (x,y) = (at(k).min(at(j)),at(k).max(at(j)));
                    ends.iter().copied().find(|e| *e >= x-1e-9*(z-a) && *e <= y+1e-9*(z-a))
                }
            };
            let after = (k1 < LOOKS).then_some(k1+1);
            let (Some(t0),Some(t1)) = (to(k0,k0.checked_sub(1)),to(k1,after)) else { continue };
            let least = 1e-9*(z-a);
            if z-t1 > least { left.push(m.over([t1,z])) }
            if t0-a > least { left.push(m.over([a,t0])) }
            continue 'next
        }
        out.push((m,s,b));
    }
    out.into_iter().map(|x| x.0).collect()
}

/// The parameters over `[t0, t1]` at which `curve`, lying at one height about `g`'s axis, is
/// nearest the axis and farthest from it (its radius's rate nought: found on 256 samples, each held
/// by Newton), with its ends; none where it does not lie level.
fn level(curve: &Curve,[t0,t1]: [f64;2],g: Frame,eps: f64) -> Option<Vec<f64>> {
    let height = |t: f64| g.local(curve.point(t))[2];
    let z0 = height(t0);
    if (0..=32).any(|k| (height(t0+(t1-t0)*k as f64/32.)-z0).abs() > eps) { return None }
    // ρ²'s rate and its own rate at `t`, in the turn's frame
    let rates = |t: f64| -> (f64,f64) {
        let (x,d,dd) = curve.d2(t);
        let (x,d,dd) = (g.local(x),g.dir_local(d),g.dir_local(dd));
        (2.*(x[0]*d[0]+x[1]*d[1]),2.*(d[0]*d[0]+d[1]*d[1]+x[0]*dd[0]+x[1]*dd[1]))
    };
    let n = 256;
    let ts: Vec<f64> = (0..=n).map(|k| t0+(t1-t0)*k as f64/n as f64).collect();
    let rs: Vec<f64> = ts.iter().map(|&t| rates(t).0).collect();
    let mut out = vec![t0];
    for k in 0..n {
        if rs[k] == 0. || rs[k].signum() == rs[k+1].signum() { continue }
        let (mut lo,mut hi) = (ts[k],ts[k+1]);
        let mut t = 0.5*(lo+hi);
        for _ in 0..80 {
            let (f,df) = rates(t);
            if f == 0. { break }
            if f.signum() == rs[k].signum() { lo = t } else { hi = t }
            let next = if df != 0. { t-f/df } else { 0.5*(lo+hi) };
            let next = if next > lo && next < hi { next } else { 0.5*(lo+hi) };
            if (next-t).abs() <= 1e-15*(1.+t.abs()) { t = next; break }
            t = next;
        }
        out.push(t);
    }
    out.push(t1);
    Some(out)
}

/// The candidates with their straight pieces along one line united: each such line's stretches
/// merged where they overlap, so no two candidates lie along one another.
fn united(cands: Vec<Meridian>,eps: f64) -> Vec<Meridian> {
    let (segs,mut out): (Vec<Meridian>,Vec<Meridian>) = cands.into_iter().partition(|m| matches!(m,Meridian::Segment {..}));
    let mut lines: Vec<(P,P,Vec<[f64;2]>)> = Vec::new();
    for s in segs {
        let Meridian::Segment {a,b} = s else { unreachable!() };
        let len = dist(a,b);
        if !(len > eps) { continue }
        let d = [(b[0]-a[0])/len,(b[1]-a[1])/len];
        let found = lines.iter().position(|(o,e,_)| {
            (e[0]*d[1]-e[1]*d[0]).abs() <= 1e-9 && ((a[0]-o[0])*e[1]-(a[1]-o[1])*e[0]).abs() <= eps
        });
        let i = found.unwrap_or_else(|| { lines.push((a,d,Vec::new())); lines.len()-1 });
        let (o,e,spans) = &mut lines[i];
        let along = |p: P| (p[0]-o[0])*e[0]+(p[1]-o[1])*e[1];
        let (s0,s1) = (along(a),along(b));
        spans.push([s0.min(s1),s0.max(s1)]);
    }
    for (o,e,mut spans) in lines {
        spans.sort_by(|x,y| x[0].total_cmp(&y[0]));
        let mut merged: Vec<[f64;2]> = Vec::new();
        for s in spans {
            match merged.last_mut() { Some(m) if s[0] <= m[1]+eps => m[1] = m[1].max(s[1]),_ => merged.push(s) }
        }
        for [s0,s1] in merged {
            out.push(Meridian::Segment {a:[o[0]+s0*e[0],o[1]+s0*e[1]],b:[o[0]+s1*e[0],o[1]+s1*e[1]]});
        }
    }
    out
}

/// How many of a polyline's chords a box is drawn about, for the crossings' search.
const CHUNK: usize = 16;

/// Where the candidates `a` and `b` cross — or where `a` crosses itself, `same` — as their
/// parameters: their samples' polylines crossing, each held to both exact curves by Newton. Only
/// chords whose runs of `CHUNK` lie in boxes meeting (grown by `near`) are read against each other,
/// so long candidates of many samples are crossed in time near their length; a candidate against
/// itself reads no chord against itself or its neighbours, and keeps a crossing only of two
/// parameters apart.
fn crossings<C: Candidate>(a: &C,b: &C,sa: &[(f64,P)],sb: &[(f64,P)],near: f64,same: bool) -> Vec<[f64;2]> {
    type Box2 = [[f64;2];2];
    let boxed = |s: &[(f64,P)]| -> Box2 { s.iter().fold([[f64::INFINITY;2],[f64::NEG_INFINITY;2]],|[lo,hi],(_,p)| [[lo[0].min(p[0]),lo[1].min(p[1])],[hi[0].max(p[0]),hi[1].max(p[1])]]) };
    let apart = |x: &Box2,y: &Box2| x[0][0] > y[1][0]+near || y[0][0] > x[1][0]+near || x[0][1] > y[1][1]+near || y[0][1] > x[1][1]+near;
    if sa.len() < 2 || sb.len() < 2 || apart(&boxed(sa),&boxed(sb)) { return vec![] }
    // each run of `CHUNK` chords, its first chord's index and the box of its points
    let runs = |s: &[(f64,P)]| -> Vec<(usize,Box2)> { (0..s.len()-1).step_by(CHUNK).map(|i| (i,boxed(&s[i..(i+CHUNK+1).min(s.len())]))).collect() };
    let (ra,rb) = (runs(sa),runs(sb));
    let ([a0,a1],[b0,b1]) = (a.span(),b.span());
    let mut out: Vec<[f64;2]> = Vec::new();
    for (ia,ba) in &ra {
        for (ib,bb) in &rb {
            if same && ib < ia || apart(ba,bb) { continue }
            for i in *ia..(ia+CHUNK).min(sa.len()-1) {
                let (p0,p1) = (sa[i].1,sa[i+1].1);
                for j in *ib..(ib+CHUNK).min(sb.len()-1) {
                    if same && j <= i+1 { continue }
                    let (q0,q1) = (sb[j].1,sb[j+1].1);
                    let (d,e) = ([p1[0]-p0[0],p1[1]-p0[1]],[q1[0]-q0[0],q1[1]-q0[1]]);
                    let den = d[0]*e[1]-d[1]*e[0];
                    if den.abs() <= 1e-300 { continue }
                    let w = [q0[0]-p0[0],q0[1]-p0[1]];
                    let (s,t) = ((w[0]*e[1]-w[1]*e[0])/den,(w[0]*d[1]-w[1]*d[0])/den);
                    if s < -SLACK || s > 1.+SLACK || t < -SLACK || t > 1.+SLACK { continue }
                    let mut x = [sa[i].0+s*(sa[i+1].0-sa[i].0),sb[j].0+t*(sb[j+1].0-sb[j].0)];
                    // Newton on `a(x₀) − b(x₁) = 0`: `da dx₀ − db dx₁ = −f`, by Cramer's rule
                    for _ in 0..50 {
                        let ((pa,da),(pb,db)) = (a.at(x[0]),b.at(x[1]));
                        let f = [pa[0]-pb[0],pa[1]-pb[1]];
                        if f[0].dhypot(f[1]) <= 1e-13*(1.+pa[0].abs()+pa[1].abs()) { break }
                        let det = cross2(db,da);
                        if det.abs() <= 1e-300 { break }
                        let dx = [cross2(f,db)/det,cross2(f,da)/det];
                        x = [(x[0]+dx[0]).clamp(a0,a1),(x[1]+dx[1]).clamp(b0,b1)];
                    }
                    // (a crossing of a candidate with itself is of two of its parameters: Newton
                    // run onto one point of it found none)
                    if same && (x[0]-x[1]).abs() <= (sa[i+1].0-sa[i].0).abs() { continue }
                    if dist(a.point(x[0]),b.point(x[1])) <= near { out.push(x) }
                }
            }
        }
    }
    out
}

/// **Membership read on the tool meshed within `bar`**, and within an eighth of it where that
/// leaves a reading unsettled — the finer mesh made once, when first asked.
pub(super) struct Meshed<'a> { tool: &'a Brep,bar: f64,pub coarse: Solid,finer: Option<Solid> }

impl<'a> Meshed<'a> {
    pub(super) fn new(tool: &'a Brep,bar: f64) -> Result<Meshed<'a>,Unbuilt> {
        Ok(Meshed {tool,bar,coarse:Solid::new(tool,bar,1.).map_err(Unbuilt::Failed)?,finer:None})
    }
    /// What `read` says of a mesh: the coarse one's, else the finer one's, else unsettled at `at`.
    pub(super) fn read(&mut self,at: V,read: impl Fn(&Solid) -> Result<bool,super::member::Unsettled>) -> Result<bool,Unbuilt> {
        if let Ok(b) = read(&self.coarse) { return Ok(b) }
        if self.finer.is_none() { self.finer = Some(Solid::new(self.tool,self.bar/8.,1.).map_err(Unbuilt::Failed)?) }
        read(self.finer.as_ref().unwrap()).map_err(|_| Unbuilt::Unsettled {at})
    }
}

/// A piece of the arrangement kept on the shadow's boundary: the candidate, its stretch (walked
/// from `t[0]` to `t[1]`, the shadow on its left) and its ends' places among the vertices.
pub(super) struct Kept { pub m: usize,pub t: [f64;2],pub ends: [usize;2] }

/// **A shadow's boundary, arranged** (the module's steps 2 and 3, and 4 but the build): the
/// vertices the kept pieces end at, the pieces, and their loops — each with a polyline along it —
/// grouped as regions, each a counter-clockwise loop and then the clockwise ones (holes) inside it.
pub(super) struct Arranged { pub vertices: Vec<P>,pub kept: Vec<Kept>,pub loops: Vec<Vec<usize>>,pub polys: Vec<Vec<P>>,
    pub regions: Vec<Vec<usize>> }

/// **Whether `a` ends on `b` beside a crossing of the two**, at `s` of the one and `t` of the other,
/// running along it from there: a contact ends on the rim it leaves tangent to it, and where the two
/// cross is then not to be told along either. That end is the one cut there is.
fn runs_out<C: Candidate>(a: &C,s: f64,b: &C,t: f64,near: f64) -> bool {
    a.span().into_iter().any(|e| {
        let gap = dist(a.point(e),a.point(s));
        gap <= 1e3*near && [0.,0.25,0.5,0.75].iter().all(|f| {
            let p = a.point(e+f*(s-e));
            dist(b.point(b.nearest(p,t)),p) <= near
        })
    })
}

/// **The candidates `cands` arranged into the boundary of a shadow** (steps 2 to 4): each split
/// where another crosses it or it crosses itself (`crossings`), and where another's end stands on it,
/// to within `near`; each piece kept where `shadow` — the shadow's membership — holds on one side of
/// it alone, read a hair to each side (under a third of the way to the nearest other candidate, and
/// past the sag `sag` of the mesh the membership reads, `size` the scale of both); the kept pieces
/// linked end to end into loops (where several meet at a point, the one turning most to the right),
/// the counter-clockwise ones regions and the clockwise ones their holes.
pub(super) fn arranged<C: Candidate>(cands: &[C],near: f64,sag: f64,size: f64,shadow: &mut dyn FnMut(P) -> Result<bool,Unbuilt>)
    -> Result<Arranged,Unbuilt> {
    // (2) the arrangement: each candidate's split parameters
    let samples: Vec<Vec<(f64,P)>> = cands.iter().map(|m| m.samples()).collect();
    // (a closed candidate split at its middle as well: its two ends one point, a span split nowhere
    // else would be no piece — a ball's or a spheroid's contact seen along a slide, crossing nothing)
    let mut splits: Vec<Vec<f64>> = cands.iter().map(|m| {
        let [a,b] = m.span();
        if dist(m.point(a),m.point(b)) <= near { vec![a,0.5*(a+b),b] } else { vec![a,b] }
    }).collect();
    for i in 0..cands.len() {
        for j in i..cands.len() {
            for [s,t] in crossings(&cands[i],&cands[j],&samples[i],&samples[j],near,i == j) {
                if i != j && (runs_out(&cands[i],s,&cands[j],t,near) || runs_out(&cands[j],t,&cands[i],s,near)) { continue }
                splits[i].push(s);
                splits[j].push(t)
            }
        }
    }
    // each candidate's ends standing on another
    let ends: Vec<P> = cands.iter().flat_map(|m| { let [a,b] = m.span(); [m.point(a),m.point(b)] }).collect();
    for (i,m) in cands.iter().enumerate() {
        for (j,&q) in ends.iter().enumerate() {
            if j/2 == i { continue }
            let best = samples[i].iter().map(|&(t,p)| (dist(p,q),t)).min_by(|x,y| x.0.total_cmp(&y.0)).unwrap().1;
            let t = m.nearest(q,best);
            if dist(m.point(t),q) <= near { splits[i].push(t) }
        }
    }
    // (3) each piece kept where the shadow lies on one side of it alone: read a hair to each side,
    // the hair under a third of the way to the nearest other candidate (so it stands in the cells
    // beside the piece, however thin), past the mesh's sag where that leaves room
    // the distance from `p` to the candidates but the piece `[t0, t1]` of candidate `i` it is on
    let clearance = |i: usize,[t0,t1]: [f64;2],p: P| -> f64 {
        let (lo,hi) = (t0.min(t1),t0.max(t1));
        let lift = |q: P| [q[0],q[1],0.];
        samples.iter().enumerate().flat_map(|(j,s)| s.windows(2).filter(move |w| j != i || w[1].0 <= lo || w[0].0 >= hi))
            .map(|w| crate::util::space::segment_distance(lift(p),lift(w[0].1),lift(w[1].1))).fold(f64::INFINITY,f64::min)
    };
    let mut vertices: Vec<P> = Vec::new();
    let mut vertex = |p: P| -> usize {
        match vertices.iter().position(|&v| dist(v,p) <= near) {
            Some(i) => i,
            None => { vertices.push(p); vertices.len()-1 }
        }
    };
    let mut kept: Vec<Kept> = Vec::new();
    for (i,m) in cands.iter().enumerate() {
        let mut ts = std::mem::take(&mut splits[i]);
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x,y| dist(m.point(*x),m.point(*y)) <= near);
        let one_sided = m.one_sided();
        for w in ts.windows(2) {
            let (pa,pb) = (m.point(w[0]),m.point(w[1]));
            if dist(pa,pb) <= near { continue }
            // read at its middle, and where that is not settled at a third and two thirds along
            let mut sides: Result<Option<(bool,bool)>,Unbuilt> = Ok(None);
            // (and where it is settled at none of them, once more further off, still in the same cells:
            // a hair off a flat side the turn slides along itself, a polyhedron's has no sag to stand clear of)
            for (f,far) in [0.,1e-2].into_iter().flat_map(|far| [0.5,1./3.,2./3.].map(|f| (f,far))) {
                let (p,d) = m.at(w[0]+f*(w[1]-w[0]));
                let l = d[0].dhypot(d[1]);
                if !(l > 0.) { continue }
                let n = scale2(left(d),1./l);
                let hair = (0.3*clearance(i,[w[0],w[1]],p)).min((8.*sag).max(1e-6*(1.+size)).max(far*dist(pa,pb))).max(1e-9*(1.+size));
                let read = shadow(add2(p,scale2(n,hair))).and_then(|l| Ok((l,!one_sided && shadow(add2(p,scale2(n,-hair)))?)));
                match read { Ok(both) => { sides = Ok(Some(both)); break }
                    Err(e) => sides = Err(e) }
            }
            let Some((left,right)) = sides? else { continue };
            if left == right { continue }
            let (a,b) = (vertex(pa),vertex(pb));
            kept.push(if left { Kept {m:i,t:[w[0],w[1]],ends:[a,b]} } else { Kept {m:i,t:[w[1],w[0]],ends:[b,a]} });
        }
    }
    // two candidates along one curve (a tool's mirror halves) keep one piece
    let mut unique: Vec<Kept> = Vec::new();
    for k in kept {
        let mid = cands[k.m].point(0.5*(k.t[0]+k.t[1]));
        let twin = unique.iter().any(|u| u.ends == k.ends && {
            let q = cands[u.m].point(0.5*(u.t[0]+u.t[1]));
            dist(q,mid) <= 1e3*near
        });
        if !twin { unique.push(k) }
    }
    let kept = unique;
    if kept.is_empty() { return Err(Unbuilt::failed("the tool's shadow has no boundary")) }
    // (4) linked into loops, the shadow on their left
    let tangent = |k: &Kept,at_end: bool| -> P {
        let (_,d) = cands[k.m].at(if at_end { k.t[1] } else { k.t[0] });
        let s = if k.t[1] >= k.t[0] { 1. } else { -1. };
        let l = d[0].dhypot(d[1]).max(1e-300);
        [s*d[0]/l,s*d[1]/l]
    };
    let mut used = vec![false;kept.len()];
    let mut loops: Vec<Vec<usize>> = Vec::new();
    while let Some(first) = used.iter().position(|u| !u) {
        let mut walk = vec![first];
        used[first] = true;
        loop {
            let last = &kept[*walk.last().unwrap()];
            if last.ends[1] == kept[first].ends[0] { break }
            let din = tangent(last,true);
            let next = (0..kept.len()).filter(|&j| !used[j] && kept[j].ends[0] == last.ends[1])
                .min_by(|&i,&j| {
                    let turn = |k: usize| { let d = tangent(&kept[k],false); (din[0]*d[1]-din[1]*d[0]).datan2(din[0]*d[0]+din[1]*d[1]) };
                    turn(i).total_cmp(&turn(j))
                });
            let Some(next) = next else {
                let at = vertices[last.ends[1]];
                return Err(Unbuilt::failed(format!("the tool's shadow's boundary does not close at ({}, {})",at[0],at[1])))
            };
            used[next] = true;
            walk.push(next);
        }
        loops.push(walk);
    }
    // each loop's polyline (each piece read at as many points as its candidate's samples hold over
    // it, sixteen at least) and its signed area: counter-clockwise a region, clockwise a hole
    let polyline = |l: &[usize]| -> Vec<P> {
        l.iter().flat_map(|&k| {
            let p = &kept[k];
            let (lo,hi) = (p.t[0].min(p.t[1]),p.t[0].max(p.t[1]));
            let s = &samples[p.m];
            let n = (s.partition_point(|(t,_)| *t < hi)-s.partition_point(|(t,_)| *t <= lo)).max(16);
            (0..n).map(move |i| cands[p.m].point(p.t[0]+(p.t[1]-p.t[0])*i as f64/n as f64))
        }).collect()
    };
    let polys: Vec<Vec<P>> = loops.iter().map(|l| polyline(l)).collect();
    let areas: Vec<f64> = polys.iter().map(|p| crate::planar::signed_area(p)).collect();
    let outers: Vec<usize> = (0..loops.len()).filter(|&i| areas[i] > 0.).collect();
    let mut holes: Vec<Vec<usize>> = vec![Vec::new();loops.len()];
    for h in (0..loops.len()).filter(|&i| areas[i] < 0.) {
        let probe = polys[h][0];
        let inside = outers.iter().copied().filter(|&o| super::region::parity(&polys[o],probe)).min_by(|&a,&b| areas[a].total_cmp(&areas[b]));
        let Some(o) = inside else { return Err(Unbuilt::failed("a hole in the tool's shadow lies in no region of it")) };
        holes[o].push(h);
    }
    let regions = outers.into_iter().map(|o| std::iter::once(o).chain(std::mem::take(&mut holes[o])).collect()).collect();
    Ok(Arranged {vertices,kept,loops,polys,regions})
}

/// **The closed solid `tool` sweeps turned a whole turn about the unit `axis` through `c`**, by its
/// shadow (the module's), membership read on the tool meshed within `bar`, built to `tol`.
pub fn turned(tool: &Brep,c: V,axis: V,bar: f64,tol: f64) -> Result<Brep,Unbuilt> {
    let g = Frame::about(c,axis);
    let size = { let (lo,hi) = tool.bounds(); norm(sub(hi,lo)) };
    let eps = 1e-9*(1.+size);
    let turn = Screw {origin:c,axis:unit(axis),ratio:1.,advance:0.};
    let reader = Reader {tool,g,located:Located::new(tool,tol),twist:turn.twist(),size,eps,tol};
    let cands = candidates(&reader)?;
    let mut meshed = Meshed::new(tool,bar)?;
    let path = Trajectory::Twist(turn);
    let near = reach(size);
    let sag = meshed.coarse.sag;
    let mut shadow = |p: P| { let x = g.at([p[0],0.,p[1]]); meshed.read(x,|s| Swept::new(s,&path,[0.,TAU]).member(x)) };
    let Arranged {vertices,kept,loops,polys,regions} = arranged(&cands,near,sag,size,&mut shadow)?;
    let swept = Swept::new(&meshed.coarse,&path,[0.,TAU]);
    let (cands,kept) = (&cands,&kept);
    let edges = |l: &[usize]| -> Result<Vec<ProfileEdge>,Unbuilt> {
        l.iter().map(|&k| { let p = &kept[k]; cands[p.m].edge(p.t,vertices[p.ends[0]],vertices[p.ends[1]],&g,tol).map_err(Unbuilt::Failed) }).collect()
    };
    let mut ed = Brep::editor();
    for region in &regions {
        let ls = region.iter().map(|&l| edges(&loops[l])).collect::<Result<_,_>>()?;
        let profile = Profile {origin:g.o,normal:g.y,names:Vec::new(),loops:ls};
        let solid = crate::build::revolve(&profile,g.o,g.z,TAU).map_err(Unbuilt::Failed)?;
        ed.join(&solid);
    }
    let out = ed.finish_checked(tol)?;
    // judged by the definition before it is returned
    // (the box holding it read in the half-plane: its reach from the axis and its heights)
    let reach = vertices.iter().chain(polys.iter().flatten()).fold(0_f64,|r,p| r.max(p[0]));
    let heights = polys.iter().flatten().fold([f64::INFINITY,f64::NEG_INFINITY],|[l,h],p| [l.min(p[1]),h.max(p[1])]);
    let corners: Vec<V> = [-reach,reach].into_iter().flat_map(|x| [-reach,reach].into_iter().flat_map(move |y| heights.map(|z| g.at([x,y,z])))).collect();
    let (domain,..) = super::closed::cube_holding(&corners,tol)?;
    super::closed::judge(&out,&swept,&domain,None,&[],tol)?;
    Ok(out)
}

