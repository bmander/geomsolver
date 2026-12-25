//! **How far a mesh's facets stand from their surface, proved** (#61): `mesh` refines by a sag it
//! measures — the surface read at a triangle's middle and at its sides' — which says nothing of the
//! surface between those points. Here every point of the surface over a facet is held, by the
//! surface's own enclosure (`enclose`). The measured sag still decides the mesh; this is read off
//! the mesh made.
//!
//! **What is bounded.** A facet is a triangle of its face's parameters lifted at its corners.
//! `Stray::Proved(d)` says that every `S(u, v)`, `(u, v)` in that triangle, is within `d` of the
//! mesh: of the facet or of one near it, and of the triangle, not of its plane.
//! (Of the facet alone would be another thing: beside a pole, and wherever a chart turns fast, the
//! surface over a facet's parameters lies along its neighbours, 16 sags off the facet itself on a
//! ball.) The strip of a face between an edge and the chord it is sampled by is over no triangle: it
//! is held apart, as two triangles of parameters that cover it (`rim`).
//!
//! **The bound.** Over a piece of the triangle with corners `uᵢ`, a point `u = Σ λᵢ uᵢ` has
//!
//! ```text
//! S(u) = Σ λᵢ S(uᵢ) + r,    r = Σ λᵢ (S(u) − S(uᵢ)) = Σ λᵢ Jᵢ (u − uᵢ),
//! ```
//!
//! each `Jᵢ` a mean of the partials along the way, so within their enclosure over the piece's box.
//! Its middle adds nothing (`Σ λᵢ (u − uᵢ) = 0`), and `Σ λᵢ |u − uᵢ|` along one parameter is at most
//! half the piece's width `h` there; so `|r| ≤ Σ h/2 · rad J`, of the second order in the piece's
//! size without a second derivative read. The distance to one triangle is convex, so the piece is
//! within the greatest of its corners' distances to it and `|r|`; each piece is measured to the
//! facet nearest its corners, or to two that share a side (`Target`). Where the partials are not enclosed (a pole of an offset) the
//! enclosure of the point alone bounds it, of the first order.
//!
//! The piece that bounds the facet worst is halved, across the side its remainder is made along (so
//! never along a ruling), until its bound is little more than a distance read (`CLOSE`), or below
//! what is asked, or the facet has been given its share of pieces (`MOST`): a bound is as loose as
//! its cost, and never too small. Every step is an interval's; a piece's corners are held as the
//! intervals its halvings round to, so the pieces cover the triangle.
//!
//! **No bound** (`Stray::Open`, naming the kind of surface) where the enclosure is not proved
//! (`Patch::proved`: a trace no curvature bounds, a contact wall's rate) or knows nothing (a pipe
//! about a curve that is no conic).
use crate::enclose::{c3,sub3,Enclosed,I3};
use crate::geom::{Surface,Uv,V};
use crate::mesh::{charted,Charts,Chord,Facet,Mesh};
use crate::topo::Brep;
use crate::util::interval::{Iv,Num};
use crate::util::space::{closest_on_triangle,distance};
use crate::KernelError;

mod rim;

/// How far the surface over a facet stands from it.
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Stray {
    /// No farther than this, proved.
    Proved(f64),
    /// Not known: a surface of this kind has no proved enclosure there.
    Open(&'static str),
}

impl Stray {
    /// The bound, where there is one.
    pub fn proved(self) -> Option<f64> { match self { Stray::Proved(d) => Some(d),Stray::Open(_) => None } }
    /// Both held: the greater, or the first with no bound.
    fn and(self,b: Stray) -> Stray {
        match (self,b) { (Stray::Proved(a),Stray::Proved(b)) => Stray::Proved(a.max(b)),(Stray::Open(_),_) => self,_ => b }
    }
}

/// The strip of a face between a chord of its boundary and the edge (`rim`): the face, the use the
/// chord samples (its loop and its place in it), the stretch of the edge, and how far the surface
/// over the strip stands from the mesh.
#[derive(Clone,Copy,Debug)]
pub struct Rim { pub face: u32,pub coedge: [usize;2],pub t: [f64;2],pub stray: Stray }

/// A mesh's facets' distances from their surfaces (`strays`).
#[derive(Clone,Debug,Default)]
pub struct Strays {
    /// Each triangle's, in the mesh's order.
    pub of: Vec<Stray>,
    /// Each triangle's corners in its face's parameters.
    pub uv: Vec<[Uv;3]>,
    /// Those of the triangles the mesh leaves out, two of whose corners are one point (a pole's),
    /// each with its face.
    pub dropped: Vec<(u32,Stray)>,
    /// Those of the strips between the faces' edges and their chords.
    pub rims: Vec<Rim>,
    /// The pieces read for them all.
    pub pieces: usize,
}

impl Strays {
    /// **How far any point of the solid's faces stands from the mesh**: the greatest of them all, or
    /// a kind that has no bound where there is one.
    pub fn most(&self) -> Stray {
        self.of.iter().copied().chain(self.dropped.iter().map(|x| x.1)).chain(self.rims.iter().map(|r| r.stray)).fold(Stray::Proved(0.),Stray::and)
    }
}

/// A bound is as close as is worth reading when it is this many times a distance read, or less.
const CLOSE: f64 = 1.25;
/// The most pieces one facet is cut into: measured to itself alone, and to the facets about it that
/// share a corner with it, then a corner with one of those, and so on out.
const MOST: [usize;4] = [64,512,1024,1024];

/// `mesh::mesh` and how far each of its facets stands from its surface: the same mesh, bit for bit.
/// A facet is read until its bound is within `CLOSE` of its own distance or of the mesh's sag, so
/// the greatest is about as close as can be said and the rest are said no closer than it asks.
pub fn strays(b: &Brep,bar: f64,angular: f64) -> Result<(Mesh,Strays),KernelError> {
    let (mesh,Charts {of:charts,dropped,chords}) = charted(b,bar,angular)?;
    // the triangles each point is a corner of
    let mut about: Vec<Vec<u32>> = vec![Vec::new();mesh.pts.len()];
    for (i,t) in mesh.tris.iter().enumerate() { for &v in t { about[v as usize].push(i as u32); } }
    let place = |t: [u32;3]| t.map(|i| mesh.pts[i as usize]);
    let enough = CLOSE*mesh.sag;
    // the triangle `uv` of a face's parameters against the triangle `own`, and those about it
    let held = |s: &Surface,uv: [Uv;3],own: [u32;3]| {
        let (mut near,mut corners) = (Vec::new(),own.to_vec());
        let (mut best,mut pieces) = (Stray::Open(s.kind()),0);
        let [us,vs] = [0,1].map(|k| [0,1,2].map(|c| uv[c][k]));
        let span = |x: [f64;3]| [x[0].min(x[1]).min(x[2]),x[0].max(x[1]).max(x[2])];
        let over = s.enclose([span(us),span(vs)]).at.map(|x| [x.lo()-enough,x.hi()+enough]);
        for most in MOST {
            let to: Vec<[V;3]> = std::iter::once(place(own)).chain(near.iter().map(|&i: &u32| place(mesh.tris[i as usize]))).collect();
            let (read,n) = stray_within(s,uv,&to,enough,most);
            pieces += n;
            best = match (best,read) { (Stray::Proved(a),Stray::Proved(b)) => Stray::Proved(a.min(b)),(_,b) => b };
            // (no bound to one facet is none to any)
            if best.proved().is_none_or(|d| d <= enough) { break }
            near = corners.iter().flat_map(|&v| about[v as usize].iter().copied()).collect();
            near.sort_unstable();
            near.dedup();
            // (those that may be within the bound sought: a pole's fan is hundreds of facets, and
            // every two that share a side are read)
            near.retain(|&i| meets(over,place(mesh.tris[i as usize])));
            corners = near.iter().flat_map(|&i| mesh.tris[i as usize]).collect();
            corners.sort_unstable();
            corners.dedup();
        }
        (best,pieces)
    };
    let of = |f: &Facet| held(&b.faces()[f.face as usize].surface,f.uv,f.at);
    // a chord's strip against the facet of its face that stands on the chord, or another on it, or
    // (the facet dropped at a pole, or halved) one at an end of it
    let rim = |c: &Chord| {
        let on = |v: u32| about[v as usize].iter().copied();
        let own = on(c.at[0]).filter(|&i| mesh.tris[i as usize].contains(&c.at[1]))
            .min_by_key(|&i| (mesh.of[i as usize] != c.face,i)).or_else(|| on(c.at[0]).chain(on(c.at[1])).next());
        let Some(own) = own else { return (Stray::Open("chord"),0) };
        let face = &b.faces()[c.face as usize];
        match rim::cover(b,face,c) {
            Err(kind) => (Stray::Open(kind),0),
            Ok(tris) => tris.into_iter().map(|uv| held(&face.surface,uv,mesh.tris[own as usize]))
                .fold((Stray::Proved(0.),0),|m,x| (m.0.and(x.0),m.1+x.1)),
        }
    };
    const RUN: usize = 256;
    let read = |facets: &[Facet]| over(facets,RUN,&of);
    let facets: Vec<Facet> = charts.iter().zip(&mesh.tris).zip(&mesh.of)
        .map(|((&uv,t),&face)| Facet {face,uv,at:*t}).collect();
    let (kept,lost,rims) = (read(&facets),read(&dropped),over(&chords,RUN,&rim));
    let pieces = kept.iter().chain(&lost).chain(&rims).map(|x| x.1).sum();
    let strays = Strays {of:kept.into_iter().map(|x| x.0).collect(),
        uv:charts,dropped:dropped.iter().zip(lost).map(|(f,x)| (f.face,x.0)).collect(),
        rims:chords.iter().zip(rims).map(|(c,x)| Rim {face:c.face,coedge:c.coedge,t:c.t,stray:x.0}).collect(),pieces};
    Ok((mesh,strays))
}

/// `f` of every item, on every core, `run` of them at a time.
fn over<T: Sync>(items: &[T],run: usize,f: &(dyn Fn(&T) -> (Stray,usize) + Sync)) -> Vec<(Stray,usize)> {
    crate::util::par::indices(items.len().div_ceil(run),|k| {
        items[k*run..((k+1)*run).min(items.len())].iter().map(f).collect::<Vec<_>>()
    }).into_iter().flatten().collect()
}

/// Whether a triangle's box meets the box `over`.
fn meets(over: [[f64;2];3],t: [V;3]) -> bool {
    (0..3).all(|k| t.iter().any(|p| p[k] >= over[k][0]) && t.iter().any(|p| p[k] <= over[k][1]))
}

/// A corner of a piece: its parameters, held, the surface's point there, held, and how far that
/// point is read from each facet near — a guide to how close a bound can come, no part of one.
struct Corner { uv: [Iv;2],at: I3,read: Vec<f64> }

/// A piece of a facet's triangle: its corners' places, the most the surface over it is off the mesh,
/// and the side (from this corner to the next) along which its remainder is made most.
struct Piece { corners: [usize;3],bound: f64,widest: usize }

/// **What a piece is measured to**: a facet (twice), or two sharing a side with how far any point of
/// their convex hull may be from them.  With `ab` the side shared and `c`, `d` their other corners,
/// every point of the hull is `(1 − s) e + s g`, `e` on `ab` and `g` on `cd`; and with `e₀` on `ab`
/// and `g₀` on `cd` at `h` from each other, `g` is within `h` of the bent line `c e₀ d`, at a point
/// `g'` of one of the two facets, which holds `(1 − s) e + s g'` with it.  So the hull is within `h`
/// of the two, and a corner within `x` of either is within `x` of it.  The surface over a facet
/// whose chart does not run evenly slides past the facet's sides onto its neighbours: measured to
/// one facet, a piece across a side is as far as it slides.
#[derive(Clone,Copy)]
struct Target { of: [usize;2],apart: f64 }

fn targets(near: &[[V;3]]) -> Vec<Target> {
    let mut out: Vec<Target> = (0..near.len()).map(|i| Target {of:[i,i],apart:0.}).collect();
    for i in 0..near.len() { for j in i+1..near.len() {
        let (s,t) = (near[i],near[j]);
        for k in 0..3 { for l in 0..3 {
            let (a,b,c) = (s[k],s[(k+1)%3],s[(k+2)%3]);
            let (p,q,d) = (t[l],t[(l+1)%3],t[(l+2)%3]);
            if a == b || !(a == p && b == q || a == q && b == p) { continue }
            let [x,y] = nearest([a,b],[c,d]);
            let on = |a: V,b: V,x: f64| -> I3 { std::array::from_fn(|k| c3(a)[k]+(c3(b)[k]-c3(a)[k]).times(x)) };
            let apart = length(sub3(on(a,b,x),on(c,d,y)));
            if apart.is_finite() { out.push(Target {of:[i,j],apart}) }
        } }
    } }
    out
}

/// Where along two segments, each from nought to one, they are about nearest: any place is sound.
fn nearest(p: [V;2],q: [V;2]) -> [f64;2] {
    use crate::util::space::{dot,sub};
    let (d,e,r) = (sub(p[1],p[0]),sub(q[1],q[0]),sub(p[0],q[0]));
    let (dd,ee,de,dr,er) = (dot(d,d),dot(e,e),dot(d,e),dot(d,r),dot(e,r));
    let unit = |x: f64| if x.is_finite() { x.clamp(0.,1.) } else { 0. };
    let x = unit((de*er-ee*dr)/(dd*ee-de*de));
    let y = unit((de*x+er)/ee);
    [unit((de*y-dr)/dd),y]
}

/// **How far `s` over the triangle `uv` of its parameters stands from the triangles `near` in
/// space** (the module's), each point of it from one of them, and how many pieces it was read over.
/// A bound under `enough` is read no closer.
pub fn stray(s: &Surface,uv: [Uv;3],near: &[[V;3]],enough: f64) -> (Stray,usize) { stray_within(s,uv,near,enough,MOST[1]) }

fn stray_within(s: &Surface,uv: [Uv;3],near: &[[V;3]],enough: f64,most: usize) -> (Stray,usize) {
    let open = Stray::Open(s.kind());
    // the triangle's box: a halving's rounding never leaves it
    let whole: [Iv;2] = std::array::from_fn(|k| Iv::point(uv[0][k]).hull(Iv::point(uv[1][k])).hull(Iv::point(uv[2][k])));
    let targets = targets(near);
    // a distance read as a float; where it is no number, as far as can be
    let far = |p: V,t: &[V;3]| {
        let d = distance(p,closest_on_triangle(p,t[0],t[1],t[2]).0);
        if d.is_nan() { f64::INFINITY } else { d }
    };
    let corner = |uv: [Iv;2]| -> Option<Corner> {
        let e = s.enclose([uv[0].bounds()?,uv[1].bounds()?]);
        if !e.proved || e.at.iter().any(|x| x.0.is_none()) { return None }
        let p = e.at.map(Iv::mid);
        Some(Corner {uv,at:e.at,read:near.iter().map(|t| far(p,t)).collect()})
    };
    let half = |x: Iv| x.bounds().map_or(f64::INFINITY,|[a,b]| ((Iv::point(b)-Iv::point(a)).times(0.5)).hi());
    let piece = |at: &[Corner],corners: [usize;3]| -> Option<Piece> {
        let three = corners.map(|c| &at[c]);
        let over: [Iv;2] = std::array::from_fn(|k| three[0].uv[k].hull(three[1].uv[k]).hull(three[2].uv[k]));
        let e = s.enclose([over[0].bounds()?,over[1].bounds()?]);
        if !e.proved { return None }
        let (hu,hv) = (Iv::point(half(over[0])),Iv::point(half(over[1])));
        let r: I3 = std::array::from_fn(|k| {
            let by = |h: Iv,d: Iv| if h.hi() == 0. { Iv::point(0.) } else { h*Iv::point(half(d)) };
            by(hu,e.d[0][k])+by(hv,e.d[1][k])
        });
        // what the piece is measured to: the nearest its corners as read, any being sound
        let to = |t: &Target| three.iter().map(|c| c.read[t.of[0]].min(c.read[t.of[1]])).fold(0.,f64::max)+t.apart;
        let mut target = targets[0];
        for t in &targets[1..] { if to(t) < to(&target) { target = *t } }
        let [one,two] = target.of;
        let from = |p: I3| if one == two { off(p,near[one]) } else { off(p,near[one]).min(off(p,near[two])) };
        let ends = three.iter().map(|c| from(c.at)).fold(0.,f64::max);
        // (an unbounded `Iv` reads as `INFINITY`)
        let by_rates = (Iv::point(ends)+Iv::point(length(r))+Iv::point(target.apart)).hi();
        // the side to halve is the longest as the remainder counts length, so a parameter the surface
        // runs straight along is never cut; as the triangle's box does where that says nothing
        let rate = |d: I3| d.iter().map(|x| half(*x)).fold(0.,f64::max);
        let scale = |x: Iv| { let w = half(x); if w > 0. { 1./w } else { 0. } };
        let along = |w: [f64;2],k: usize| {
            let (p,q) = (three[k].uv,three[(k+1)%3].uv);
            (0..2).map(|c| w[c]*(p[c].mid()-q[c].mid()).abs()).sum::<f64>()
        };
        let widest = |w: [f64;2]| (0..3).map(|k| (k,along(w,k))).fold((0,0.),|m,x| if x.1 > m.1 { x } else { m });
        let by = [rate(e.d[0]),rate(e.d[1])];
        let side = if by.iter().all(|x| x.is_finite()) { widest(by) } else { (0,0.) };
        let side = if side.1 > 0. { side } else { widest(whole.map(scale)) };
        Some(Piece {corners,bound:by_rates.min(off(e.at,near[one])),widest:side.0})
    };
    let least = |c: &Corner| c.read.iter().copied().fold(f64::INFINITY,f64::min);
    let Some(mut at) = uv.iter().map(|p| corner(p.map(Iv::point))).collect::<Option<Vec<_>>>() else { return (open,1) };
    let Some(first) = piece(&at,[0,1,2]) else { return (open,1) };
    let mut seen = at.iter().map(least).fold(0.,f64::max);
    // nor is a bound read closer than the rounding of the coordinates it is read in
    let enough = enough.max(64.*f64::EPSILON*near.iter().flatten().flatten().fold(0f64,|m,x| m.max(x.abs())));
    let mut pieces = vec![first];
    loop {
        let (worst,bound) = pieces.iter().enumerate().map(|(i,p)| (i,p.bound))
            .fold((0,-1.),|m,x| if x.1 > m.1 { x } else { m });
        if bound <= enough.max(CLOSE*seen) || pieces.len() >= most {
            return (if bound.is_finite() { Stray::Proved(bound) } else { open },pieces.len())
        }
        let Piece {corners,widest:k,..} = pieces.swap_remove(worst);
        let (a,b,c) = (corners[k],corners[(k+1)%3],corners[(k+2)%3]);
        let between = std::array::from_fn(|k| (at[a].uv[k]+at[b].uv[k]).times(0.5).meet(whole[k]));
        let Some(middle) = corner(between) else { return (open,pieces.len()+1) };
        seen = seen.max(least(&middle));
        at.push(middle);
        let m = at.len()-1;
        for t in [[a,m,c],[m,b,c]] {
            let Some(p) = piece(&at,t) else { return (open,pieces.len()+1) };
            pieces.push(p);
        }
    }
}

/// The length of `v`, no less than any it holds.
fn length(v: I3) -> f64 {
    let m = v.map(|x| Iv::point(x.mag()));
    if m.iter().any(|x| x.0.is_none()) { return f64::INFINITY }
    (m[0]*m[0]+m[1]*m[1]+m[2]*m[2]).sqrt().hi()
}

/// The most any point of the box `p` is from the triangle `t`: from a point of it — the nearest to
/// the box's middle, near enough — written as weights that are its own exactly, so the point is the
/// triangle's whatever they rounded to.
fn off(p: I3,t: [V;3]) -> f64 {
    if p.iter().any(|x| x.0.is_none()) { return f64::INFINITY }
    let mid = p.map(Iv::mid);
    let near = closest_on_triangle(mid,t[0],t[1],t[2]).0;
    // (a triangle of no area may have no nearest point read: its longest side's to the middle then)
    let near = if near.iter().all(|x| x.is_finite()) { near } else { mid };
    let [x,y] = weights(near,t);
    let [a,b,c] = t.map(c3);
    let q: I3 = std::array::from_fn(|k| a[k]+(b[k]-a[k]).times(x)+(c[k]-a[k]).times(y));
    length(sub3(p,q))
}

/// The weights of `t`'s second and third corners at its point `q`: neither less than nought, nor
/// both together more than one. Of a triangle with no area, a point of its longest side.
fn weights(q: V,t: [V;3]) -> [f64;2] {
    use crate::util::space::{cross,dot,norm,sub};
    let (b,c,q) = (sub(t[1],t[0]),sub(t[2],t[0]),sub(q,t[0]));
    let n = cross(b,c);
    let along = |d: V| { let l = dot(d,d); if l > 0. { (dot(q,d)/l).clamp(0.,1.) } else { 0. } };
    let (bb,cc) = (dot(b,b),dot(c,c));
    let [x,y] = if norm(n) > 1e-12*bb.max(cc) {
        let l = dot(n,n);
        [dot(cross(q,c),n)/l,dot(cross(b,q),n)/l].map(|w| w.max(0.))
    } else if bb >= cc { [along(b),0.] } else { [0.,along(c)] };
    // (a sum a rounding past one is brought within it)
    let sum = x+y;
    if sum >= 1. { let k = (1.-4.*f64::EPSILON)/sum; [x*k,y*k] } else { [x,y] }
}
