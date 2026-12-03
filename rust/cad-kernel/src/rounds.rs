//! **Edges rounded together, the kernel placing every piece**: `rounded(b, edges, r, tol)` rounds a
//! set of a solid's edges to the radius `r` in one call. Where the edges are straight, each between
//! two planes or a plane and a cylinder along its ruling, and every vertex they reach has three
//! edges, the solid is built anew by surgery on its boundary — nothing fitted:
//!
//! - each edge's round is a **cylinder** about its spine, where the two faces moved `r` the ball's
//!   way meet in the edge's section (`spine_of`): a plane moved along its normal, a cylinder about
//!   an axis along the edge grown or shrunk by `r` — the ball inside the material at a convex edge,
//!   in the void at a concave one;
//! - each face keeps its loops, each rounded edge's use replaced by the round's **contact line** on
//!   the face (a ruling of a cylinder), between where its run ends at the corners at its two ends;
//! - each corner is closed by how many of its three edges are rounded (`Close`). All three, of one
//!   convexity: a **sphere** about the ball touching its three faces, its triangle bounded by the
//!   three rounds' arcs where they end — each spine runs through that ball's centre, so each round
//!   ends in the plane through it square to its edge, on a great circle of the ball. Two, the
//!   third edge sharp: the two runs go on past the corner to a **mitre**, the plane through the
//!   crossing of their spines bisecting their axes — the two cylinders mirror each other in it, so
//!   they meet along the one ellipse there — the sharp edge (any curve) shortened to where the
//!   contacts meet it. Where one's arc turns further than the other's (their faces meet the face
//!   they share at different angles, or one is a cylinder), the ellipse ends where the shorter
//!   touches its far face, and the longer **runs on past it, out on that face**, to where its own
//!   contact meets the sharp edge. One: the run **runs out** on the third face, its end where its
//!   cylinder meets that face's surface (`run_out`) — a plane's section of it (a circle or an
//!   ellipse), or on a curved face the curve the two meet in, traced through the points where each
//!   of the cylinder's rulings meets it — which that face takes between the two sharp edges it
//!   shortens. All three, one of them of the other convexity from the pair beside the face they
//!   share, its faces square to that face: the pair's ball rolls round the lone round on a
//!   **torus** about its axis, of radii `2r` and `r`, whose foot the shared face keeps.
//!
//! What the surgery cannot build is refused by name: a face beside a round neither a plane nor a
//! cylinder along it, a face met at a corner on no plane, cylinder, cone, sphere or torus, an edge
//! no line does, a vertex of other than three edges, a corner where three rounds meet beside a face
//! no plane carries, convex and concave edges at a vertex one of whose edges stays sharp, or where
//! the lone round's faces lean to the pair's (its ball would run on a pipe round an ellipse), a
//! mitre whose rounds end off the edge they leave sharp, a round that never meets the face it runs
//! out on, and a round the faces beside it cannot hold (a contact line run past its corners, a
//! sharp edge it ends on shortened to nothing). Where two corners' balls are one, the round between
//! them vanishes, and a face its rounds close to no area is gone (a plate rounded to half its
//! thickness). Edges of which no two share a vertex, some running out, are rounded instead each in
//! turn by `fillet::roll` (any faces it rolls between), each piece cut off a convex edge and filled
//! in at a concave one. Edges that cannot be rounded as they stand, with a face between two of
//! them, may swallow it (`swallowed`).
use super::boolean::{combined,Op};
use super::geom::{around,Curve,Frame,Surface,Uv,V};
use super::topo::{reverse_loop,Brep,Coedge,Edge,EdgeCurve,Face,Pcurve};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::collections::{BTreeMap,BTreeSet};
use std::f64::consts::{PI,TAU};

/// One rounded edge: its two faces (`[a, b]`) and their outward normals where the round touches
/// them (each the same all along a ruling), the run's sense along the edge, whether it is convex,
/// and a point of its spine.
struct Round {
    edge: usize,
    faces: [usize;2],
    normals: [V;2],
    d: V,
    convex: bool,
    /// The cylinder's axes, `z` along the spine and `x` from it toward the contact on `faces[0]` (its
    /// origin set where it is used, at a corner's ball's centre); and the arc's angle from there to
    /// the contact on the other face.
    axes: Frame,
    turn: f64,
    spine: V,
}

/// How a corner the rounds reach is closed, by how many of its three edges are rounded.
enum Close {
    /// All three: the ball touching its three faces, a sphere's triangle between the rounds' arcs.
    Ball,
    /// Two, the third edge `sharp` left so: the two rounds run on past the corner to meet in the
    /// plane through the crossing of their spines square to `m` (`m` the difference of the ways
    /// they run from the corner), which bisects their axes, so the two cylinders mirror each other
    /// in it and cross in one ellipse there. Where one's arc turns further than the other's (`long`,
    /// an index into the rounds: their faces meet the face `shared` they both lie beside at
    /// different angles, or one of them is curved), the ellipse ends where the shorter one touches
    /// its far face, and the longer runs on beyond it, out on that face, to where its own contact
    /// meets the sharp edge.
    Mitre { sharp: usize,shared: usize,m: V,long: Option<usize> },
    /// One: it runs out on the face `face` it does not lie beside, its end where its cylinder meets
    /// that face's surface.
    End { face: usize },
    /// All three, the round `lone` (an index into the rounds) of the other convexity from the two
    /// beside the face `shared`, its faces square to that face: the pair's ball rolls round the
    /// lone round's cylinder on a torus about its axis, of radii `2r` and `r` — the lone round ending
    /// level with the pair's spines, each of the pair square to its spine where it meets the torus,
    /// and the shared face, of outward normal `n`, keeping the torus's foot, a circle of radius `2r`.
    Torus { lone: usize,shared: usize,n: V },
}

/// A corner the rounds reach: the point on each of their axes it is read from (the
/// centre of the ball touching its three faces, where three rounds meet; the crossing of the two
/// spines at a mitre; where one runs out, the foot of the corner on its axis); the rounds meeting
/// there (indices into the rounds); the vertex where the contact on each face beside a round there
/// ends; how it is closed; and, at a mitre, where the sharp edge ends now.
/// Each round's own point on its axis is the centre but at a torus's corner (`axis`), and each
/// round's touches are keyed by the round and the face (a torus's pair touch the face they share at
/// two points).
struct Corner { centre: V,here: Vec<usize>,axis: BTreeMap<usize,V>,touches: BTreeMap<(usize,usize),u32>,close: Close,
    sharp_end: Option<u32> }

impl Corner {
    /// Where the rounds here touch face `f`, read by any of them (they touch it at one vertex but a
    /// torus's shared face).
    fn on(&self,f: usize) -> Option<u32> { self.touches.iter().find(|((_,g),_)| *g == f).map(|(_,&w)| w) }
}

/// Where the line through `p` along `d` meets the plane through `q` square to `m` (`d` not square
/// to `m`).
fn meet(p: V,d: V,(q,m): (V,V)) -> V { add(p,scale(d,dot(sub(q,p),m)/dot(d,m))) }

/// Whether the surgery reads a surface by its implicit form (`Surface::implicit`): a plane, a
/// cylinder, a cone, a sphere or a torus.
fn analytic(s: &Surface) -> bool {
    matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..))
}

/// Face `f`'s outward normal at `p` on it, or why the surgery cannot read it.
fn outward(f: &Face,p: V) -> Result<V,String> {
    if !analytic(&f.surface) {
        return Err(format!("a round meeting a face `{}` on a {}: only faces on planes, cylinders, cones, spheres and tori \
            are closed on in one call",f.name,f.surface.kind()))
    }
    let n = f.surface.normal(f.surface.inverse(p)).ok_or_else(|| format!("the face `{}` has no normal at {p:?}",f.name))?;
    Ok(if f.reversed { scale(n,-1.) } else { n })
}

/// Where the line through `p` along the unit `d` meets the surface `s` (`analytic`) nearest `p + t d`,
/// Newton's steps along the line from there; none where they do not settle on it within `tol`.
fn hit(s: &Surface,p: V,d: V,mut t: f64,tol: f64) -> Option<V> {
    for _ in 0..64 {
        let x = add(p,scale(d,t));
        let slope = dot(s.gradient(x),d);
        if !(slope.abs() > 1e-9) { return None }
        let step = s.implicit(x)/slope;
        t -= step;
        if step.abs() <= 1e-6*tol { break }
    }
    let x = add(p,scale(d,t));
    (s.implicit(x).abs() <= 1e-3*tol).then_some(x)
}

/// Where the lines through `p` along `d` and through `q` along `e` cross: the middle of their
/// nearest points, and how far apart those stand; none where they run parallel.
fn crossing(p: V,d: V,q: V,e: V) -> Option<(V,f64)> {
    let w = sub(p,q);
    let (a,b,c,dw,ew) = (dot(d,d),dot(d,e),dot(e,e),dot(d,w),dot(e,w));
    let den = a*c-b*b;
    if !(den > 1e-12) { return None }
    let (x,y) = (add(p,scale(d,(b*ew-c*dw)/den)),add(q,scale(e,(a*ew-b*dw)/den)));
    Some((scale(add(x,y),0.5),distance(x,y)))
}

/// `uv` on the surface `s` with each coordinate the surface turns round in (a cylinder's or a
/// cone's angle, a sphere's longitude, both of a torus's) moved by whole turns to stand nearest
/// `near`'s.
fn unwrapped(s: &Surface,mut uv: Uv,near: Uv) -> Uv {
    let turns = match s {
        Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) => [true,false],
        Surface::Torus(..) => [true,true],
        _ => [false,false],
    };
    for k in 0..2 { if turns[k] { uv[k] += TAU*((near[k]-uv[k])/TAU).round(); } }
    uv
}

/// A face beside a straight round read in the round's section (the plane square to it through a
/// point of its edge, in a frame's coordinates there), moved by the ball's radius the way the ball
/// stands: a plane's line, the points `y` with `n · y = h`; or a cylinder's circle, about an axis
/// along the round, of centre `a` and radius `ρ`.
enum Moved { Line([f64;2],f64),Circle([f64;2],f64) }

impl Moved {
    /// Where two meet: none, one or two points.
    fn meet(&self,o: &Moved) -> Vec<[f64;2]> {
        let perp = |n: [f64;2]| [-n[1],n[0]];
        let at = |a: [f64;2],n: [f64;2],s: f64| [a[0]+s*n[0],a[1]+s*n[1]];
        match (self,o) {
            (&Moved::Line(n,h),&Moved::Line(m,k)) => {
                let det = n[0]*m[1]-n[1]*m[0];
                if !(det.abs() > 1e-12) { return vec![] }
                vec![[(h*m[1]-k*n[1])/det,(n[0]*k-m[0]*h)/det]]
            }
            (&Moved::Line(n,h),&Moved::Circle(a,rho)) | (&Moved::Circle(a,rho),&Moved::Line(n,h)) => {
                let s = h-(n[0]*a[0]+n[1]*a[1]);
                let w = rho*rho-s*s;
                if w < 0. { return vec![] }
                let foot = at(a,n,s);
                vec![at(foot,perp(n),w.sqrt()),at(foot,perp(n),-w.sqrt())]
            }
            (&Moved::Circle(a,ra),&Moved::Circle(c,rc)) => {
                let d = (c[0]-a[0]).hypot(c[1]-a[1]);
                if !(d > 0.) { return vec![] }
                let u = [(c[0]-a[0])/d,(c[1]-a[1])/d];
                let l = (ra*ra-rc*rc+d*d)/(2.*d);
                let w = ra*ra-l*l;
                if w < 0. { return vec![] }
                let foot = at(a,u,l);
                vec![at(foot,perp(u),w.sqrt()),at(foot,perp(u),-w.sqrt())]
            }
        }
    }
}

/// **The spine of a straight round** along the edge through `o` along the unit `d` between `faces`,
/// the ball of radius `r` standing in the material where `side` is 1 and in the void where −1: in
/// the round's section, where the two faces moved by `r` the ball's way meet nearest the edge. Each
/// face a plane, or a cylinder about an axis along the edge — the edge one of its rulings, the
/// round touching it along another — so the spine is a line along the edge and the round a
/// cylinder. A point of the spine, and each face's outward normal where the round touches it (the
/// same all along its contact).
fn spine_of(b: &Brep,faces: [usize;2],o: V,d: V,side: f64,r: f64) -> Result<(V,[V;2]),String> {
    let fr = Frame::about(o,d);
    let flat = |p: V| -> [f64;2] { let l = fr.local(p); [l[0],l[1]] };
    let mut moved = Vec::new();
    for f in faces {
        let face = &b.faces[f];
        moved.push(match face.surface {
            Surface::Plane(_) => { let n = outward(face,o)?; Moved::Line([dot(n,fr.x),dot(n,fr.y)],-side*r) }
            Surface::Cylinder(c,big) if norm(cross(c.z,d)) <= 1e-9 => {
                let way = if face.reversed { -1. } else { 1. };
                let rho = big-way*side*r;
                if !(rho > 0.) { return Err(format!("a round of {r} as wide as the cylinder `{}` it rounds beside",face.name)) }
                Moved::Circle(flat(c.o),rho)
            }
            ref s => return Err(format!("a round beside a face `{}` on a {}: only rounds between planes, or along a \
                cylinder's ruling, are built in one call",face.name,s.kind())),
        });
    }
    let y = moved[0].meet(&moved[1]).into_iter().min_by(|p,q| p[0].hypot(p[1]).total_cmp(&q[0].hypot(q[1])))
        .ok_or_else(|| format!("no ball of radius {r} touches both `{}` and `{}` along the edge through {o:?}",
            b.faces[faces[0]].name,b.faces[faces[1]].name))?;
    let c = fr.at([y[0],y[1],0.]);
    let mut normals = [[0.;3];2];
    for (k,f) in faces.into_iter().enumerate() {
        let face = &b.faces[f];
        normals[k] = match face.surface {
            Surface::Cylinder(cy,_) => {
                let foot = add(cy.o,scale(cy.z,dot(sub(c,cy.o),cy.z)));
                scale(unit(sub(c,foot)),if face.reversed { -1. } else { 1. })
            }
            _ => outward(face,o)?,
        };
    }
    Ok((c,normals))
}

/// The edge where round `rd`'s cylinder, about the axis through `o` along its run, meets the plane
/// `(q, m)`, between the vertices `ends` at its angles `span` (from the contact on its first face,
/// increasing): a circle where the plane stands square to the axis, else an ellipse, the plane
/// section of a cylinder — its minor axis `r` along the plane square to the axis, its major `r /
/// cos φ` (`φ` the plane's lean from square), its parameter the cylinder's angle measured from
/// where its major axis stands.
#[allow(clippy::too_many_arguments)]
fn section(out: &mut Brep,rd: &Round,o: V,(q,m): (V,V),ends: [u32;2],span: [f64;2],r: f64,tol: f64) -> Result<u32,String> {
    let z = rd.axes.z;
    let along = dot(z,m);
    let c = add(o,scale(z,dot(sub(q,o),m)/along));
    let (curve,t) = if 1.-along.abs() <= 1e-12 {
        (Curve::Circle(Frame {o:c,..rd.axes},r),span)
    } else {
        // the circle's axes square to the axis, `y` in the plane and `xc` carried along the axis onto
        // it as the major axis
        let y = unit(cross(m,z));
        let xc = cross(y,z);
        let major = add(xc,scale(z,-dot(xc,m)/along));
        let start = around(-dot(xc,rd.axes.y).datan2(dot(xc,rd.axes.x)),0.,TAU);
        let x = unit(major);
        (Curve::Ellipse(Frame {o:c,x,y,z:cross(x,y)},r*norm(major),r),span.map(|a| start+a))
    };
    for (k,&w) in ends.iter().enumerate() {
        let gap = distance(curve.point(t[k]),out.vertices[w as usize].p);
        if gap > 1e3*tol { return Err(format!("a round's end, where its cylinder meets a plane, stands {gap:e} off its contact")) }
    }
    Ok(out.edge(EdgeCurve::Curve(curve),t,ends))
}

/// **A round run out on a face**: the edge where round `rd`'s cylinder, about the axis through
/// `o`, meets the surface `s` between the vertices `ends` on both. On a plane its section
/// (`section`); else the curve the two meet in, traced through the points where each of the
/// cylinder's rulings between the two ends' angles meets `s` — each found on it exactly, so the
/// trace lies on both surfaces, nothing fitted. Refused where a ruling between them misses `s`.
fn run_out(out: &mut Brep,rd: &Round,o: V,s: &Surface,ends: [u32;2],r: f64,tol: f64) -> Result<u32,String> {
    let angle = |w: u32| { let [x,y,_] = Frame {o,..rd.axes}.local(out.vertices[w as usize].p); y.datan2(x) };
    let (ends,span) = if angle(ends[0]) <= angle(ends[1]) { (ends,[angle(ends[0]),angle(ends[1])]) }
        else { ([ends[1],ends[0]],[angle(ends[1]),angle(ends[0])]) };
    if let Surface::Plane(fr) = *s { return section(out,rd,o,(fr.o,fr.z),ends,span,r,tol) }
    const STRETCHES: usize = 32;
    let [p0,p1] = ends.map(|w| out.vertices[w as usize].p);
    let mut along = dot(sub(p0,o),rd.axes.z);
    let mut pts = vec![p0];
    for i in 1..STRETCHES {
        let a = span[0]+(span[1]-span[0])*i as f64/STRETCHES as f64;
        let foot = add(o,add(scale(rd.axes.x,r*a.dcos()),scale(rd.axes.y,r*a.dsin())));
        let q = hit(s,foot,rd.axes.z,along,tol)
            .ok_or_else(|| format!("a round run out on a {} leaves it between its contacts",s.kind()))?;
        along = dot(sub(q,o),rd.axes.z);
        pts.push(q);
    }
    pts.push(p1);
    let cylinder = Surface::Cylinder(Frame {o,..rd.axes},r);
    let traced = super::geom::Traced::new(cylinder,s.clone(),pts,false);
    Ok(out.edge(EdgeCurve::Curve(Curve::Traced(std::sync::Arc::new(traced))),[0.,STRETCHES as f64],ends))
}

/// Loop `l` closed where a round runs out on its face `f`: between a use ending at one end of one
/// of `arcs` and the next starting at its other, that arc, its pcurve its inverse on `f`'s surface,
/// each end's parameters read beside the use it meets there (on a surface that turns round, on
/// the same turn as it).
fn closed_by(out: &Brep,l: Vec<Coedge>,arcs: &[u32],f: &Face) -> Result<Vec<Coedge>,String> {
    let s = &f.surface;
    // a use's parameters at its start or its end
    let end_of = |c: &Coedge,last: bool| {
        let ed = &out.edges[c.edge as usize];
        c.pcurve.at(ed.t[usize::from(last != c.reversed)],ed,s,&out.vertices)
    };
    let mut closed = Vec::new();
    for (i,c) in l.iter().enumerate() {
        closed.push(c.clone());
        let next = &l[(i+1)%l.len()];
        let (to,from) = (out.ends(c)[1],out.ends(next)[0]);
        if to == from { continue }
        let e = arcs.iter().copied().find(|&e| { let v = out.edges[e as usize].v; v == [to,from] || v == [from,to] })
            .ok_or_else(|| format!("the face `{}` is left open where a round runs out on it",f.name))?;
        let v = out.edges[e as usize].v;
        let beside = |w: u32| if w == to { end_of(c,true) } else { end_of(next,false) };
        let at = |w: u32| unwrapped(s,s.inverse(out.vertices[w as usize].p),beside(w));
        closed.push(Coedge {edge:e,reversed:v[0] != to,pcurve:Pcurve::Inverse {a:at(v[0]),b:at(v[1])}});
    }
    Ok(closed)
}

/// `b` with `edges` (indices into `b.edges`) rounded to the radius `r`, to the tolerance `tol` (the
/// module's rules). Where they cannot be rounded as they stand and a face lies between two of them,
/// that face may be one the round swallows (`swallowed`).
pub fn rounded(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Result<Brep,String> {
    rounded_as_given(b,edges,r,tol).or_else(|why| match narrow_face(b,edges,r) {
        None => Err(why),
        Some((f,beside)) => swallowed(b,edges,f,&beside,r,tol).map_err(|not| format!("{why}; nor is it swallowed: {not}")),
    })
}

/// A face two of `edges` bound, between it and two other faces, narrower than a ball of radius
/// `r`: those two edges stand nearer each other than `2r` somewhere (read at 17 points of each). The
/// face, and the face across each of its chosen edges.
fn narrow_face(b: &Brep,edges: &[usize],r: f64) -> Option<(usize,BTreeMap<usize,usize>)> {
    let uses = b.uses();
    let chosen: BTreeSet<usize> = edges.iter().copied().filter(|&e| e < b.edges.len()).collect();
    let points = |e: usize| { let ed = &b.edges[e]; (0..=16).map(|k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/16.,&b.vertices))
        .collect::<Vec<V>>() };
    let near = |e: usize,g: usize| { let (p,q) = (points(e),points(g));
        p.iter().any(|&x| q.iter().any(|&y| distance(x,y) < 2.*r)) };
    (0..b.faces.len()).find_map(|f| {
        // the faces across each chosen edge of `f`
        let across: BTreeMap<usize,usize> = chosen.iter().filter_map(|&e| match uses[e][..] {
            [(x,..),(y,..)] if x == f && y != f => Some((e,y)),
            [(x,..),(y,..)] if y == f && x != f => Some((e,x)),
            _ => None,
        }).collect();
        let narrow = across.iter().any(|(&e,&g)| across.iter().any(|(&h,&k)| k != g && near(e,h)));
        narrow.then_some((f,across))
    })
}

/// **A face the round swallows**: a face `F` two of `edges` bound, between it and two other faces
/// `G` and `H`, narrower than the ball (`narrow_face`; `beside` the face across each of its chosen
/// edges) — a corner broken by a flat thinner than the round — is not touched by a ball of radius
/// `r` at all: the ball rolls between `G` and `H` as they would meet without `F`, and passes clear
/// of it. So `F` is deleted (`defeature::deleted`, `G` and `H` run on until they meet), the edge
/// where they meet rounded in place of `F`'s, with the rest of `edges`, and the answer kept only
/// where `F` is gone from it: every point read along `F`'s edges stands clear of the rounded
/// solid's boundary, all on one side of it (out of it past a convex round, in it under a concave
/// one).
fn swallowed(b: &Brep,edges: &[usize],f: usize,beside: &BTreeMap<usize,usize>,r: f64,tol: f64) -> Result<Brep,String> {
    use super::query::{Located,Place};
    let name = &b.faces[f].name;
    let solid = super::defeature::deleted(b,&[f],tol).map_err(|e| format!("`{name}` is not deleted: {e}"))?;
    let middle = |s: &Brep,e: usize| { let ed = &s.edges[e]; ed.point(0.5*(ed.t[0]+ed.t[1]),&s.vertices) };
    // every other chosen edge, as it stands on the solid `F` is deleted from
    let located = Located::new(&solid,tol);
    let mut kept: Vec<usize> = Vec::new();
    for &e in edges.iter().filter(|e| !beside.contains_key(e)) {
        let at = middle(b,e);
        let near = (0..solid.edges.len() as u32).filter(|&g| located.edge_gap(g,at) <= tol)
            .map(|g| (located.nearest(g,at).1,g as usize)).min_by(|x,y| x.0.total_cmp(&y.0));
        match near {
            Some((d,g)) if d <= tol => kept.push(g),
            _ => return Err(format!("the edge through {at:?} is not on the solid `{name}` is deleted from")),
        }
    }
    // the edges where the faces beside `F` meet now, each on two of their surfaces
    let surfaces: Vec<&Surface> = beside.values().collect::<BTreeSet<_>>().into_iter().map(|&g| &b.faces[g].surface).collect();
    let bar = 1e3*tol;
    let met: Vec<usize> = (0..solid.edges.len()).filter(|&e| {
        let at = middle(&solid,e);
        surfaces.iter().filter(|s| s.implicit(at).abs() <= bar).count() >= 2
            && !(0..b.edges.len()).any(|g| distance(middle(b,g),at) <= bar)
    }).collect();
    if met.is_empty() { return Err(format!("the faces beside `{name}` do not meet once it is deleted")) }
    kept.extend(met);
    let out = rounded(&solid,&kept,r,tol)?;
    // `F` gone: read along each of its edges, clear of the result's boundary and on one side
    let located = Located::new(&out,tol);
    let mut places = b.faces[f].loops.iter().flatten().flat_map(|c| {
        let ed = &b.edges[c.edge as usize];
        (1..8).map(move |k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/8.,&b.vertices))
    }).map(|p| located.solid_place(p));
    let first = places.next();
    if first == Some(Place::On) || places.any(|p| Some(p) != first) {
        return Err(format!("a ball of radius {r} rolled where `{name}` was deleted still touches it"))
    }
    Ok(out)
}

fn rounded_as_given(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Result<Brep,String> {
    if !(r > 0.) { return Err(format!("a round of radius {r}")) }
    let mut edges: Vec<usize> = edges.to_vec();
    edges.sort_unstable();
    edges.dedup();
    if let Some(&e) = edges.iter().find(|&&e| e >= b.edges.len()) { return Err(format!("no edge {e} to round")) }
    if edges.is_empty() { return Ok(b.clone()) }
    // the edges at each vertex the rounds reach, and whether all three of them are rounded
    let mut at: BTreeMap<u32,Vec<usize>> = BTreeMap::new();
    for (e,ed) in b.edges.iter().enumerate() { for v in ed.v { at.entry(v).or_default().push(e); } }
    let reached: BTreeSet<u32> = edges.iter().flat_map(|&e| b.edges[e].v).collect();
    let whole = |v: &u32| { let es = &at[v]; es.len() == 3 && es.iter().all(|e| edges.binary_search(e).is_ok()) };
    // no two rounds meet, and some runs out: each rolled on its own, between any faces
    if !reached.iter().all(whole) && reached.len() == 2*edges.len() {
        return rolled_in_turn(b,&edges,r)
    }
    if let Some(v) = reached.iter().find(|v| at[*v].len() != 3) {
        return Err(format!("rounds meeting at {:?}, where {} edges meet: only a corner of three edges is closed by its \
            rounds",b.vertices[*v as usize].p,at[v].len()))
    }
    surgery(b,&edges,&at,&reached,r,tol)
}

/// `rounded` where no two of `edges` share a vertex: each rolled against the solid in turn.
fn rolled_in_turn(b: &Brep,edges: &[usize],r: f64) -> Result<Brep,String> {
    // each edge picked by its middle, as it stands on the solid first given
    let middles: Vec<V> = edges.iter().map(|&e| { let ed = &b.edges[e]; ed.point(0.5*(ed.t[0]+ed.t[1]),&b.vertices) }).collect();
    let mut solid = b.clone();
    for at in middles {
        let round = super::fillet::roll(&solid,at,r,super::geom::tolerance(solid.size()))?;
        solid = combined(&solid,&round.piece,if round.concave { Op::Union } else { Op::Cut },0.).map_err(|e| e.to_string())?;
    }
    Ok(solid)
}

/// A plane face's outward normal, or why it has none: a corner where three rounds meet is closed
/// between planes only.
fn plane_normal(f: &Face) -> Result<V,String> {
    match f.surface {
        Surface::Plane(fr) => Ok(if f.reversed { scale(fr.z,-1.) } else { fr.z }),
        ref s => Err(format!("three rounds meeting beside a face `{}` on a {}: a corner where three meet is closed \
            between planes only",f.name,s.kind())),
    }
}

/// The parameters at the middle of edge `e` of `b` on face `f`, as its use there reads them.
fn uv_beside(b: &Brep,f: usize,e: usize) -> Option<Uv> {
    let face = &b.faces[f];
    let c = face.loops.iter().flatten().find(|c| c.edge as usize == e)?;
    let ed = &b.edges[e];
    Some(c.pcurve.at(0.5*(ed.t[0]+ed.t[1]),ed,&face.surface,&b.vertices))
}

fn surgery(b: &Brep,edges: &[usize],at: &BTreeMap<u32,Vec<usize>>,reached: &BTreeSet<u32>,r: f64,tol: f64)
    -> Result<Brep,String> {
    let is_round = |e: usize| edges.binary_search(&e).is_ok();
    let uses = b.uses();
    // each round's faces, directions and convexity
    let mut rounds: Vec<Round> = Vec::new();
    for &e in edges {
        let ed = &b.edges[e];
        let (p0,p1) = (b.vertices[ed.v[0] as usize].p,b.vertices[ed.v[1] as usize].p);
        if !matches!(ed.curve,EdgeCurve::Curve(Curve::Line {..})) {
            return Err(format!("a round along an edge from {p0:?} to {p1:?} that is no line: only straight edges are \
                rounded in one call"))
        }
        let [ua,ub] = match uses[e][..] { [a,b] if a.0 != b.0 => [a,b],_ => return Err(format!("the edge from {p0:?} to {p1:?} \
            bounds {} uses of faces, not two faces",uses[e].len())) };
        let len = distance(p0,p1);
        if !(len > tol) { return Err(format!("a round along an edge of no length at {p0:?}")) }
        let d = scale(sub(p1,p0),1./len);
        // across from the edge into each face: its interior is on the left of a use, seen from outside
        let faces = [ua.0,ub.0];
        let mut across = [[0.;3];2];
        let mut at_edge = [[0.;3];2];
        for (k,(fi,li,ci)) in [ua,ub].into_iter().enumerate() {
            at_edge[k] = outward(&b.faces[fi],p0)?;
            let along = if b.faces[fi].loops[li][ci].reversed { scale(d,-1.) } else { d };
            across[k] = unit(cross(at_edge[k],along));
        }
        let convex = dot(across[0],at_edge[1]) < 0.;
        if !(norm(cross(across[0],across[1])) > 1e-9) {
            return Err(format!("the faces `{}` and `{}` meet along {p0:?}–{p1:?} tangent or folded flat: no ball rounds them",
                b.faces[faces[0]].name,b.faces[faces[1]].name))
        }
        // from the spine toward each contact: along each face's outward normal there at a convex
        // edge, the ball inside the material; against it at a concave one, the ball in the void
        let side = if convex { 1. } else { -1. };
        let (spine,normals) = spine_of(b,faces,p0,d,side,r)?;
        let (x,to_b) = (scale(normals[0],side),scale(normals[1],side));
        // the axis turned so the arc runs the positive way from `x` to the other contact
        let z = if dot(to_b,cross(d,x)) < 0. { scale(d,-1.) } else { d };
        let y = cross(z,x);
        let turn = dot(to_b,y).datan2(dot(to_b,x));
        rounds.push(Round {edge:e,faces,normals,d,convex,axes:Frame {o:[0.;3],x,y,z},turn,spine});
    }
    // the new boundary: untouched vertices kept; each corner's rounds touching its faces where
    // their contacts end
    let mut out = Brep::default();
    let mut kept_vertex: BTreeMap<u32,u32> = BTreeMap::new();
    for (v,vx) in b.vertices.iter().enumerate() {
        if !reached.contains(&(v as u32)) { kept_vertex.insert(v as u32,out.vertices.len() as u32); out.vertices.push(*vx); }
    }
    let mut corners: BTreeMap<u32,Corner> = BTreeMap::new();
    let mut touched: Vec<u32> = Vec::new();
    for &v in reached {
        let p = b.vertices[v as usize].p;
        let here: Vec<usize> = (0..rounds.len()).filter(|&k| b.edges[rounds[k].edge].v.contains(&v)).collect();
        // one round of the other convexity from the rest, where three meet
        let lone = here.iter().copied().find(|&k| here.iter().filter(|&&j| rounds[j].convex == rounds[k].convex).count() == 1)
            .filter(|_| here.len() == 3);
        if lone.is_none() && here.iter().any(|&k| rounds[k].convex != rounds[here[0]].convex) {
            return Err(format!("convex and concave rounds meeting at {p:?}, where an edge stays sharp: a corner between \
                them is closed only where all three of its edges are rounded"))
        }
        // the three faces there
        let ids: Vec<usize> = at[&v].iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).collect::<BTreeSet<_>>().into_iter().collect();
        if ids.len() != 3 { return Err(format!("the corner at {p:?} lies between {} faces, not three",ids.len())) }
        // the centre `r` inside each face a round lies beside at a convex corner, outside at a
        // concave one
        let side = |k: usize| if rounds[k].convex { -1. } else { 1. };
        let (centre,close,axis) = match (lone,&here[..]) {
            (_,[_,_,_]) => {
                let mut faces: BTreeMap<usize,V> = BTreeMap::new();
                for &f in &ids { faces.insert(f,plane_normal(&b.faces[f])?); }
                let n: Vec<V> = faces.values().copied().collect();
                let [na,nb,nc] = n[..] else { unreachable!("a corner of three faces") };
                if !(dot(na,cross(nb,nc)).abs() > 1e-9) { return Err(format!("the corner at {p:?} has two of its faces parallel")) }
                let sign = side(here.iter().copied().find(|&k| Some(k) != lone).expect("a round meeting another"));
                let level = |f: usize| dot(faces[&f],p)+sign*r;
                let (centre,close) = match lone {
                    Some(lone) => {
                        // the lone round's faces, and the face the pair share, square to both
                        let [fa,fb] = rounds[lone].faces;
                        let shared = ids.iter().copied().find(|f| !rounds[lone].faces.contains(f)).expect("a corner of three faces");
                        let nf = faces[&shared];
                        if dot(faces[&fa],nf).abs() > 1e-9 || dot(faces[&fb],nf).abs() > 1e-9 {
                            return Err(format!("convex and concave rounds meeting at {p:?}, `{}` and `{}` leaning to `{}`: a \
                                corner between them is closed only where the faces beside the one round stand square to the \
                                face the other two share (the pair's ball rolling round it on a torus)",b.faces[fa].name,
                                b.faces[fb].name,b.faces[shared].name))
                        }
                        // the lone round's axis level with the pair's spines: `r` off the shared face the
                        // pair's way, `r` off each of its own faces its own way
                        let centre = super::ssi::solve3([faces[&fa],faces[&fb],nf],
                            [level(fa)-2.*sign*r,level(fb)-2.*sign*r,level(shared)]);
                        (centre,Close::Torus {lone,shared,n:nf})
                    }
                    None => (super::ssi::solve3([na,nb,nc],[level(ids[0]),level(ids[1]),level(ids[2])]),Close::Ball),
                };
                // each round's point on its axis: the centre, but for the pair at a torus's corner,
                // `2r` across from the lone round's axis toward the face beside each
                let axis = here.iter().map(|&k| (k,match close {
                    Close::Torus {lone,shared,..} if k != lone => {
                        let beside = rounds[k].faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces");
                        add(centre,scale(faces[&beside],2.*sign*r))
                    }
                    _ => centre,
                })).collect();
                (centre,close,axis)
            }
            (None,&[j,k]) => {
                // the face both lie beside, and the one beside each alone
                let shared = rounds[j].faces.into_iter().find(|f| rounds[k].faces.contains(f))
                    .ok_or_else(|| format!("the rounds meeting at {p:?} lie beside no face together"))?;
                let sharp = at[&v].iter().copied().find(|&e| !is_round(e)).expect("a corner of three edges, two rounded");
                // both spines lie in the face they share moved by `r`, so they cross
                let (centre,gap) = crossing(rounds[j].spine,rounds[j].d,rounds[k].spine,rounds[k].d)
                    .ok_or_else(|| format!("the rounds meeting at {p:?} run parallel"))?;
                if gap > 1e3*tol { return Err(format!("the rounds meeting at {p:?} pass {gap:e} apart: they meet in no mitre")) }
                let away = |k: usize| if b.edges[rounds[k].edge].v[0] == v { rounds[k].d } else { scale(rounds[k].d,-1.) };
                let m = unit(sub(away(j),away(k)));
                // where one's arc turns further, it runs on past the mitre
                let long = match rounds[j].turn-rounds[k].turn {
                    t if t.abs() <= 1e-12 => None,
                    t if t > 0. => Some(j),
                    _ => Some(k),
                };
                (centre,Close::Mitre {sharp,shared,m,long},here.iter().map(|&k| (k,centre)).collect())
            }
            (None,&[k]) => {
                let rd = &rounds[k];
                let face = ids.iter().copied().find(|f| !rd.faces.contains(f)).expect("a corner of three faces");
                if dot(rd.d,outward(&b.faces[face],p)?).abs() <= 1e-9 {
                    return Err(format!("a round ending at {p:?} runs along `{}`, never out on it",b.faces[face].name))
                }
                let centre = add(rd.spine,scale(rd.d,dot(sub(p,rd.spine),rd.d)));
                (centre,Close::End {face},BTreeMap::from([(k,centre)]))
            }
            _ => unreachable!("a corner of three edges"),
        };
        let mut corner = Corner {centre,here,axis,touches:BTreeMap::new(),close,sharp_end:None};
        // the face beside each round of a mitre other than the one they share
        let far = |k: usize,shared: usize| rounds[k].faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces");
        // each face beside a round touched where its contact meets the plane the run ends in, or
        // the face it runs out on (where two corners' balls are one — a plate rounded to half its
        // thickness — they touch a face they share at one vertex)
        for &k in &corner.here {
            let rd = &rounds[k];
            for (f,nf) in rd.faces.into_iter().zip(rd.normals) {
                // a point of the contact on `f`, which runs along the round
                let from = sub(corner.axis[&k],scale(nf,side(k)*r));
                let plane = match corner.close {
                    Close::Ball | Close::Torus {..} => Some((corner.axis[&k],rd.d)),
                    Close::Mitre {shared,long,..} if long == Some(k) && f != shared => None,
                    Close::Mitre {m,..} => Some((corner.centre,m)),
                    Close::End {..} => None,
                };
                let q = match (plane,&corner.close) {
                    (Some(cut),_) => {
                        if dot(rd.d,cut.1).abs() <= 1e-9 { return Err(format!("a round ending at {p:?} runs along the plane it ends in")) }
                        meet(from,rd.d,cut)
                    }
                    // the longer round of a mitre run on, out on the shorter one's far face; or a
                    // round run out on the face it ends on
                    (None,close) => {
                        let face = match *close {
                            Close::Mitre {shared,..} => far(corner.here.iter().copied().find(|&j| j != k).expect("a mitre's pair"),shared),
                            Close::End {face} => face,
                            _ => unreachable!("a corner closed by a plane"),
                        };
                        hit(&b.faces[face].surface,from,rd.d,dot(sub(p,from),rd.d),tol).ok_or_else(|| format!("a round ending \
                            at {p:?} never meets `{}`: it does not run out on it",b.faces[face].name))?
                    }
                };
                let same = touched.iter().copied().find(|&w| distance(out.vertices[w as usize].p,q) <= tol);
                let w = same.unwrap_or_else(|| { let w = out.vertex(q); touched.push(w); w });
                let shared = matches!(corner.close,Close::Torus {shared,..} if shared == f);
                if !shared && corner.on(f).is_some_and(|was| was != w) {
                    return Err(format!("the rounds meeting at {p:?} touch `{}` at two points",b.faces[f].name))
                }
                corner.touches.insert((k,f),w);
            }
        }
        // a mitre's sharp edge ends where both contacts meet it, or where the longer round's does;
        // where the shorter's far touch is the longer's to the tolerance, their arcs are one
        if let Close::Mitre {sharp,shared,long,..} = corner.close {
            let end = match long {
                None => {
                    let [x,y] = [0,1].map(|i| corner.on(uses[sharp][i].0));
                    if x != y { return Err(format!("the rounds meeting at {p:?} touch the edge they leave sharp at two points")) }
                    x.expect("a mitre touching its sharp edge")
                }
                Some(l) => {
                    let short = corner.here.iter().copied().find(|&j| j != l).expect("a mitre's pair");
                    let q = corner.touches[&(l,far(l,shared))];
                    if corner.touches[&(short,far(short,shared))] == q {
                        if let Close::Mitre {ref mut long,..} = corner.close { *long = None; }
                    }
                    q
                }
            };
            // which lies on that edge's curve
            if let EdgeCurve::Curve(ref c) = b.edges[sharp].curve {
                let q = out.vertices[end as usize].p;
                let gap = distance(c.point(c.inverse(q)),q);
                if gap > 1e3*tol {
                    return Err(format!("the rounds meeting at {p:?} end {gap:e} off the edge they leave sharp: they do not close"))
                }
            }
            corner.sharp_end = Some(end);
        }
        corners.insert(v,corner);
    }
    // the edges kept, those a corner reached ending where the rounds touch them now (a mitre's
    // sharp edge, the edges a run ends between), along the same curve
    let mut kept_edge: BTreeMap<usize,u32> = BTreeMap::new();
    for (e,ed) in b.edges.iter().enumerate() {
        if is_round(e) { continue }
        kept_edge.insert(e,out.edges.len() as u32);
        if ed.v.iter().all(|w| !corners.contains_key(w)) {
            out.edges.push(Edge {v:ed.v.map(|v| kept_vertex[&v]),..ed.clone()});
            continue
        }
        let ends = ed.v.map(|w| match corners.get(&w) {
            None => kept_vertex[&w],
            Some(c) => match c.close {
                Close::Mitre {sharp,..} if sharp == e => c.sharp_end.expect("a mitre's sharp edge's end"),
                _ => uses[e].iter().find_map(|&(f,..)| c.on(f)).expect("a sharp edge beside a round"),
            },
        });
        let (was,now) = (ed.v.map(|w| b.vertices[w as usize].p),ends.map(|w| out.vertices[w as usize].p));
        let held = || format!("a round of {r} is larger than the faces beside the edge from {:?} to {:?} can hold: it \
            takes the edge, which it leaves sharp, to nothing",was[0],was[1]);
        match ed.curve {
            EdgeCurve::Curve(Curve::Line {..}) => {
                let len = distance(now[0],now[1]);
                if !(dot(sub(now[1],now[0]),sub(was[1],was[0])) > tol*distance(was[0],was[1])) { return Err(held()) }
                out.edges.push(Edge {curve:EdgeCurve::Curve(Curve::Line {p:now[0],d:scale(sub(now[1],now[0]),1./len)}),t:[0.,len],
                    v:ends,tol:0.});
            }
            EdgeCurve::Curve(ref c) => {
                // each end a corner moved read on the curve, on the turn of the end it was (a conic)
                let turns = matches!(c,Curve::Circle(..) | Curve::Ellipse(..));
                let mut t = ed.t;
                for k in 0..2 {
                    if !corners.contains_key(&ed.v[k]) { continue }
                    let s = c.inverse(now[k]);
                    t[k] = if turns { s+TAU*((ed.t[k]-s)/TAU).round() } else { s };
                    let gap = distance(c.point(t[k]),now[k]);
                    if gap > 1e3*tol { return Err(format!("a round ends {gap:e} off the edge from {:?} to {:?}",was[0],was[1])) }
                }
                if !(t[1]-t[0] > 0.) || distance(now[0],now[1]) <= tol && ends[0] != ends[1] { return Err(held()) }
                out.edges.push(Edge {curve:ed.curve.clone(),t,v:ends,tol:0.});
            }
            EdgeCurve::Degenerate => return Err(format!("a degenerate edge at {:?} a round ends at",was[0])),
        }
    }
    // each round's contact lines on its two faces, each with its use's line in the face's
    // parameters, and the edges at its two ends, each from the touch on its first face to the
    // other's: an arc, a mitre's ellipse (and past it a longer round's run out on the face beyond),
    // or its end on the face it runs out on
    let mut contact: BTreeMap<(usize,usize),(u32,Pcurve)> = BTreeMap::new();
    let mut arcs: Vec<[Vec<u32>;2]> = Vec::new();
    let mut mitres: BTreeMap<u32,u32> = BTreeMap::new();
    let mut runs_out: BTreeMap<usize,Vec<u32>> = BTreeMap::new();
    // a round whose corners' balls are one has no length: it vanishes, its arc at either end the
    // same edge, and its faces' loops go straight on past it (an upright edge of a plate rounded to
    // half its thickness)
    let mut gone: BTreeSet<usize> = BTreeSet::new();
    for (k,rd) in rounds.iter().enumerate() {
        let ed = &b.edges[rd.edge];
        let [c0,c1] = ed.v.map(|v| &corners[&v]);
        if matches!((&c0.close,&c1.close),(Close::Ball,Close::Ball)) && distance(c0.centre,c1.centre) <= tol {
            gone.insert(rd.edge);
            let arc = out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:c0.centre,..rd.axes},r)),[0.,rd.turn],
                [c0.touches[&(k,rd.faces[0])],c0.touches[&(k,rd.faces[1])]]);
            arcs.push([vec![arc],vec![arc]]);
            continue
        }
        for f in rd.faces {
            let (a,z) = (c0.touches[&(k,f)],c1.touches[&(k,f)]);
            let (pa,pz) = (out.vertices[a as usize].p,out.vertices[z as usize].p);
            if !(dot(sub(pz,pa),rd.d) > tol) {
                return Err(format!("a round of {r} along {:?}–{:?} is larger than the face `{}` can hold: its contact runs \
                    past the corners",b.vertices[ed.v[0] as usize].p,b.vertices[ed.v[1] as usize].p,b.faces[f].name))
            }
            let e = out.edge(EdgeCurve::Curve(Curve::Line {p:pa,d:unit(sub(pz,pa))}),[0.,distance(pa,pz)],[a,z]);
            let face = &b.faces[f];
            let pcurve = match face.surface {
                Surface::Plane(frame) => {
                    let uv = |p: V| -> Uv { let [u,v,_] = frame.local(p); [u,v] };
                    Pcurve::Line {a:uv(pa),b:uv(pz)}
                }
                ref s => {
                    let near = uv_beside(b,f,rd.edge).unwrap_or(s.inverse(pa));
                    Pcurve::Inverse {a:unwrapped(s,s.inverse(pa),near),b:unwrapped(s,s.inverse(pz),near)}
                }
            };
            contact.insert((rd.edge,f),(e,pcurve));
        }
        let mut ends: [Vec<u32>;2] = [vec![],vec![]];
        for (end,&v) in ed.v.iter().enumerate() {
            let c = &corners[&v];
            let touches = [c.touches[&(k,rd.faces[0])],c.touches[&(k,rd.faces[1])]];
            ends[end] = match c.close {
                Close::Ball | Close::Torus {..} =>
                    vec![out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:c.axis[&k],..rd.axes},r)),[0.,rd.turn],touches)],
                Close::Mitre {shared,m,long,..} => {
                    // the ellipse, the shorter round's section by the mitre from its touch on the
                    // face both lie beside to its far one, built by the first of the two to reach it
                    let other = c.here.iter().copied().find(|&j| j != k).expect("a mitre's pair");
                    let short = if long == Some(k) { other } else { k };
                    let mitre = match mitres.get(&v) {
                        Some(&e) => e,
                        None => {
                            let sr = &rounds[short];
                            let st = sr.faces.map(|f| c.touches[&(short,f)]);
                            let e = section(&mut out,sr,c.centre,(c.centre,m),st,[0.,sr.turn],r,tol)?;
                            mitres.insert(v,e);
                            e
                        }
                    };
                    if long != Some(k) { vec![mitre] } else {
                        // past it, the longer round out on the shorter's far face, to its own contact
                        let far = |j: usize| rounds[j].faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces");
                        let wall = far(short);
                        let ends = [c.touches[&(short,wall)],c.touches[&(k,far(k))]];
                        let run = run_out(&mut out,rd,c.axis[&k],&b.faces[wall].surface,ends,r,tol)?;
                        runs_out.entry(wall).or_default().push(run);
                        if rd.faces[0] == shared { vec![mitre,run] } else { vec![run,mitre] }
                    }
                }
                Close::End {face} => {
                    let e = run_out(&mut out,rd,c.axis[&k],&b.faces[face].surface,touches,r,tol)?;
                    runs_out.entry(face).or_default().push(e);
                    vec![e]
                }
            };
        }
        arcs.push(ends);
    }
    // each torus: its foot on the face the pair share, the circle of radius `2r` about the lone
    // round's axis from where the pair beside the lone round's first face touches it to where the
    // other does, which that face's loop takes; and its patch between the lone round's end arc (`v =
    // π`, where it touches the lone round's cylinder), the pair's end arcs (its meridians at `u = 0`
    // and `u = turn`) and its foot (a quarter turn round the tube toward the shared face), its
    // material on the pair's side
    let mut tori: Vec<Face> = Vec::new();
    for (&v,c) in &corners {
        let Close::Torus {lone,shared,n:nf} = c.close else { continue };
        let rd = &rounds[lone];
        let pair = |f: usize| c.here.iter().copied().find(|&k| rounds[k].faces.contains(&f) && k != lone).expect("a pair round");
        let pairs = rd.faces.map(pair);
        let convex = rounds[pairs[0]].convex;
        let sign = if convex { -1. } else { 1. };
        let [t0,t1] = rd.faces.map(|f| c.touches[&(lone,f)]);
        let [g0,g1] = pairs.map(|k| c.touches[&(k,shared)]);
        let foot = out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:sub(c.centre,scale(nf,sign*r)),..rd.axes},2.*r)),
            [0.,rd.turn],[g0,g1]);
        runs_out.entry(shared).or_default().push(foot);
        let frame = Frame {o:c.centre,..rd.axes};
        let down = if -sign*dot(nf,frame.z) > 0. { PI/2. } else { 1.5*PI };
        let end = |k: usize| arcs[k][usize::from(b.edges[rounds[k].edge].v[1] == v)][0];
        let uv: BTreeMap<u32,Uv> = BTreeMap::from([(t0,[0.,PI]),(t1,[rd.turn,PI]),(g0,[0.,down]),(g1,[rd.turn,down])]);
        let walk = |e: u32,from: u32| {
            let ed = &out.edges[e as usize];
            Coedge {edge:e,reversed:ed.v[0] != from,pcurve:Pcurve::Inverse {a:uv[&ed.v[0]],b:uv[&ed.v[1]]}}
        };
        let mut l = vec![walk(end(lone),t0),walk(end(pairs[1]),t1),walk(foot,g1),walk(end(pairs[0]),g0)];
        let at = [uv[&t0],uv[&t1],uv[&g1],uv[&g0]];
        let area: f64 = (0..4).map(|i| { let (p,q) = (at[i],at[(i+1)%4]); p[0]*q[1]-p[1]*q[0] }).sum();
        let reversed = !convex;
        if (area > 0.) == reversed { l = reverse_loop(l); }
        tori.push(Face {surface:Surface::Torus(frame,2.*r,r),reversed,loops:vec![l],name:"corner".into()});
    }
    // the faces: each use of a rounded edge walked along its contact line instead, in the same
    // sense, and past a round that vanished; each edge a corner shortened along its line, and where
    // a round runs out on a face, its arc between the two edges it ends between. A face whose loop
    // closes on itself with no area — two contact lines between the same two vertices, the side of
    // a plate rounded to half its thickness — is gone, and the two rounds either side of it meet
    // along the one line
    let mut same: BTreeMap<u32,u32> = BTreeMap::new();
    for (fi,f) in b.faces.iter().enumerate() {
        let frame = f.surface.frame();
        let uv = |w: u32| -> Uv { let [u,v,_] = frame.local(out.vertices[w as usize].p); [u,v] };
        let mut loops: Vec<Vec<Coedge>> = f.loops.iter().map(|l| l.iter().filter(|c| !gone.contains(&(c.edge as usize)))
            .map(|c| match contact.get(&(c.edge as usize,fi)) {
                Some((e,pc)) => Coedge {edge:*e,reversed:c.reversed,pcurve:pc.clone()},
                None if b.edges[c.edge as usize].v.iter().any(|w| corners.contains_key(w)) => {
                    let e = kept_edge[&(c.edge as usize)];
                    let [a,z] = out.edges[e as usize].v;
                    let pcurve = match (&f.surface,&out.edges[e as usize].curve) {
                        (Surface::Plane(_),EdgeCurve::Curve(Curve::Line {..})) => Pcurve::Line {a:uv(a),b:uv(z)},
                        (s,_) => {
                            // each end read on the turn the use's own end was on
                            let was = &b.edges[c.edge as usize];
                            let near = |k: usize| c.pcurve.at(was.t[k],was,s,&b.vertices);
                            let on = |w: u32,k: usize| unwrapped(s,s.inverse(out.vertices[w as usize].p),near(k));
                            Pcurve::Inverse {a:on(a,0),b:on(z,1)}
                        }
                    };
                    Coedge {edge:e,reversed:c.reversed,pcurve}
                }
                None => Coedge {edge:kept_edge[&(c.edge as usize)],..c.clone()},
            }).collect()).collect();
        if let Some(ends) = runs_out.get(&fi) {
            loops = loops.into_iter().map(|l| closed_by(&out,l,ends,f)).collect::<Result<_,_>>()?;
        }
        let closed_on_itself = |l: &[Coedge]| match l {
            [x,y] => {
                let (ex,ey) = (&out.edges[x.edge as usize],&out.edges[y.edge as usize]);
                (ex.v == ey.v || ex.v == [ey.v[1],ey.v[0]])
                    && [ex,ey].iter().all(|e| matches!(e.curve,EdgeCurve::Curve(Curve::Line {..})))
            }
            _ => false,
        };
        if loops.iter().any(Vec::is_empty) {
            return Err(format!("the face `{}` is rounded away to nothing",f.name))
        }
        if loops.iter().any(|l| closed_on_itself(l)) {
            if loops.len() > 1 {
                return Err(format!("the face `{}` is rounded to nothing along one of its loops and not another",f.name))
            }
            same.insert(loops[0][1].edge,loops[0][0].edge);
            continue
        }
        out.faces.push(Face {loops,..f.clone()});
    }
    // each round's cylinder: its end at its first corner, far contact, its end at the other walked
    // back, near contact back — counter-clockwise in its parameters where the run's sense and the
    // arc's agree, its material inside at a convex edge. An arc on a sphere or square to the spine
    // is a line of its parameters; any other end (a mitre's ellipse, a run's on a face) its curve
    // inverted, its ends at their angles from the touch on the first face (`u = 0`) toward the
    // other's (`u = turn`)
    for (k,rd) in rounds.iter().enumerate() {
        if gone.contains(&rd.edge) { continue }
        let ed = &b.edges[rd.edge];
        // from the first corner's point on the axis
        let frame = Frame {o:corners[&ed.v[0]].axis[&k],..rd.axes};
        let (la,lb) = (contact[&(rd.edge,rd.faces[0])].0,contact[&(rd.edge,rd.faces[1])].0);
        let uv = |w: u32| -> Uv { let [x,y,z] = frame.local(out.vertices[w as usize].p); [y.datan2(x),z] };
        let line = |e: u32| { let v = out.edges[e as usize].v; Pcurve::Line {a:uv(v[0]),b:uv(v[1])} };
        // the use of `e` from the vertex `from`
        let walk = |e: u32,from: u32| -> Coedge {
            let ed = &out.edges[e as usize];
            let pcurve = match ed.curve {
                EdgeCurve::Curve(Curve::Circle(..)) => line(e),
                _ => Pcurve::Inverse {a:uv(ed.v[0]),b:uv(ed.v[1])},
            };
            Coedge {edge:e,reversed:ed.v[0] != from,pcurve}
        };
        let mut l = Vec::new();
        let mut tip = out.edges[la as usize].v[0];
        for &e in &arcs[k][0] { let c = walk(e,tip); tip = out.ends(&c)[1]; l.push(c); }
        l.push(Coedge {edge:lb,reversed:false,pcurve:line(lb)});
        tip = out.edges[lb as usize].v[1];
        for &e in arcs[k][1].iter().rev() { let c = walk(e,tip); tip = out.ends(&c)[1]; l.push(c); }
        l.push(Coedge {edge:la,reversed:true,pcurve:line(la)});
        let va = out.edges[la as usize].v.map(|w| uv(w)[1]);
        let reversed = !rd.convex;
        if (va[1] > va[0]) == reversed { l = reverse_loop(l); }
        out.faces.push(Face {surface:Surface::Cylinder(frame,r),reversed,loops:vec![l],name:"round".into()});
    }
    out.faces.extend(tori);
    // each corner's sphere where three rounds meet: its frame's poles and seam turned away from the
    // triangle, which stands about `u = π` on its equator; the three arcs walked end to start
    for (&v,ball) in corners.iter().filter(|(_,c)| matches!(c.close,Close::Ball)) {
        let middle = unit(ball.touches.values().fold([0.;3],|s,&t| add(s,sub(out.vertices[t as usize].p,ball.centre))));
        let frame = Frame::new(ball.centre,Frame::about(ball.centre,middle).x,scale(middle,-1.));
        let sphere = Surface::Sphere(frame,r);
        // each arc's use, from one touch to the other, in its edge's sense
        let arc_of = |k: usize| { let end = usize::from(b.edges[rounds[k].edge].v[1] == v); arcs[k][end][0] };
        let mut walk: Vec<(u32,bool)> = vec![(arc_of(ball.here[0]),false)];
        let mut left: Vec<u32> = ball.here[1..].iter().map(|&k| arc_of(k)).collect();
        let mut tip = out.edges[walk[0].0 as usize].v[1];
        while !left.is_empty() {
            let i = left.iter().position(|&e| out.edges[e as usize].v.contains(&tip)).ok_or("a corner's arcs do not close")?;
            let e = left.remove(i);
            let rev = out.edges[e as usize].v[1] == tip;
            tip = out.edges[e as usize].v[usize::from(!rev)];
            walk.push((e,rev));
        }
        // each use's ends on the sphere, and where it starts
        let (mut l,corners): (Vec<Coedge>,Vec<Uv>) = walk.iter().map(|&(e,rev)| {
            let ends = out.edges[e as usize].v.map(|w| sphere.inverse(out.vertices[w as usize].p));
            (Coedge {edge:e,reversed:rev,pcurve:Pcurve::Inverse {a:ends[0],b:ends[1]}},ends[usize::from(rev)])
        }).unzip();
        // the triangle's turn in the sphere's parameters, from its corners
        let area: f64 = (0..3).map(|i| { let (p,q) = (corners[i],corners[(i+1)%3]); p[0]*q[1]-p[1]*q[0] }).sum();
        let reversed = !rounds[ball.here[0]].convex;
        if (area > 0.) == reversed { l = reverse_loop(l); }
        out.faces.push(Face {surface:sphere,reversed,loops:vec![l],name:"corner".into()});
    }
    // each line a face closed on itself left used by the round beside it as the other's, its
    // pcurve's ends in that edge's order where it runs the other way (a contact's pcurve is a line)
    for c in out.faces.iter_mut().flat_map(|f| f.loops.iter_mut().flatten()) {
        let Some(&e) = same.get(&c.edge) else { continue };
        if out.edges[e as usize].v != out.edges[c.edge as usize].v {
            c.reversed = !c.reversed;
            c.pcurve = match c.pcurve {
                Pcurve::Line {a,b} => Pcurve::Line {a:b,b:a},
                Pcurve::Inverse {a,b} => Pcurve::Inverse {a:b,b:a},
                Pcurve::Curve(_) => return Err("a round's contact laid by a curve of its own".into()),
            };
        }
        c.edge = e;
    }
    let out = if gone.is_empty() && same.is_empty() { out } else { out.compacted() };
    out.check(tol).map_err(|e| format!("the rounded solid: {e}"))?;
    Ok(out)
}
