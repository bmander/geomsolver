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
//!   ellipse), or on a curved face the curve the two meet in, in closed form where the kernel has
//!   one, else traced through the points where each of the cylinder's rulings crosses it (proved,
//!   `query::curve_surface`) — which that face takes between the two sharp edges it
//!   shortens. All three, one of them of the other convexity from the pair beside the face they
//!   share: the pair's ball rolls round the lone round on a **pipe** of radius `r` about the conic
//!   its centre runs on, `r` off the shared face and `2r` from the lone axis — a circle where the
//!   lone round's faces stand square to the shared face (the pipe a torus of radii `2r` and `r`),
//!   an ellipse where they lean (a drafted boss, #1076) — whose foot the shared face keeps.
//!
//! What the surgery cannot build is refused by name: a face beside a round neither a plane nor a
//! cylinder along it, a face met at a corner on no plane, cylinder, cone, sphere or torus, an edge
//! no line does, a vertex of other than three edges, a corner where three rounds meet beside a face
//! no plane carries, convex and concave edges at a vertex one of whose edges stays sharp, or where
//! the lone round leans 60° or more from the shared face's normal (the pipe would fold on itself), a
//! mitre whose rounds end off the edge they leave sharp, a round that never meets the face it runs
//! out on, and a round the faces beside it cannot hold (a contact line run past its corners, a
//! sharp edge it ends on shortened to nothing). Where two corners' balls are one, the round between
//! them vanishes, and a face its rounds close to no area is gone (a plate rounded to half its
//! thickness). Edges of which no two share a vertex, some running out, are rounded instead each in
//! turn by `fillet::roll` (any faces it rolls between), each piece cut off a convex edge and filled
//! in at a concave one. Edges that cannot be rounded as they stand, with a face between two of
//! them, may swallow it (`swallowed`).
use crate::KernelError;
use super::boolean::{combined,Op};
use super::geom::{around,Curve,Frame,Offset,Surface,Uv,V};
use super::ssi::Ssi;
use super::topo::{reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,FaceSource,Pcurve,VertexId};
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

impl Round {
    /// The face it lies beside other than `shared`.
    fn far(&self,shared: usize) -> usize { self.faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces") }
}

/// How a corner the rounds reach is closed, by how many of its three edges are rounded.
enum Close {
    /// All three: the ball touching its three faces, a sphere's triangle between the rounds' arcs.
    Ball,
    /// Two, the third edge `sharp` left so: the two rounds (`pair`, indices into the rounds, the one
    /// whose arc turns less first) run on past the corner to meet in the plane through the crossing
    /// of their spines square to `m` (the difference of the ways they run from the corner), which
    /// bisects their axes, so the two cylinders mirror each other in it and cross in one ellipse
    /// there: from the touch on the face `shared` they both lie beside to where the first touches
    /// its far face. The second's contact meets the sharp edge, which ends there; where that is
    /// not the ellipse's end (its arc turns further: its faces meet the shared one at another
    /// angle, or one of them is curved), it runs on past the ellipse, out on the first's far face,
    /// to there.
    Mitre { sharp: usize,shared: usize,m: V,pair: [usize;2] },
    /// One: it runs out on the face `face` it does not lie beside, its end where its cylinder meets
    /// that face's surface.
    End { face: usize },
    /// All three, the round `lone` (an index into the rounds) of the other convexity from the two
    /// beside the face `shared`, of outward normal `n`: the pair's ball rolls round the lone round's
    /// cylinder with its centre `r` off the shared face and `2r` from the lone axis, on the conic
    /// where the plane `r` off that face cuts the cylinder of radius `2r` about the axis — a circle
    /// where the lone round's faces stand square to the shared one, else an ellipse (a drafted
    /// boss). Its corner is the tube of radius `r` about that conic (a torus of radii `2r` and `r`
    /// about the circle), each of the pair ending square to its spine where the spine touches the
    /// conic, the lone round ending where the tube touches its cylinder — the conic moved halfway
    /// in to the axis, a section of the cylinder, in the plane through the centre of normal
    /// `2n − (n·d) d` (`d` along the axis; square to it where the faces stand square) — and the
    /// shared face keeping the tube's foot, the conic moved `r` onto it.
    Torus { lone: usize,shared: usize,n: V },
}

/// A corner the rounds reach: the point on each of their axes it is read from (the centre of the
/// ball touching its three faces, where three rounds meet; the crossing of the two spines at a
/// mitre; where one runs out, the foot of the corner on its axis); the rounds meeting there
/// (indices into the rounds); the vertex where the contact on each face beside a round there ends;
/// and how it is closed. Each round's own point on its axis is the centre but at a torus's corner
/// (`axis`), and each round's touches are keyed by the round and the face (a torus's pair touch the
/// face they share at two points).
struct Corner { centre: V,here: Vec<usize>,axis: BTreeMap<usize,V>,touches: BTreeMap<(usize,usize),VertexId>,close: Close }

impl Corner {
    /// Where the rounds here touch face `f`, read by any of them (they touch it at one vertex but a
    /// torus's shared face).
    fn on(&self,f: usize) -> Option<VertexId> { self.touches.iter().find(|((_,g),_)| *g == f).map(|(_,&w)| w) }
}

/// Where the line through `p` along `d` meets the plane through `q` square to `m` (`d` not square
/// to `m`).
fn meet(p: V,d: V,(q,m): (V,V)) -> V { add(p,scale(d,dot(sub(q,p),m)/dot(d,m))) }

/// Face `f`'s outward normal at `p` on it, where its surface is a plane, a cylinder, a cone, a
/// sphere or a torus; or why the surgery cannot read it.
fn outward(f: &Face,p: V) -> Result<V,KernelError> {
    if !matches!(f.surface,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) {
        return Err(KernelError::failed(format!("a round meeting a face `{}` on a {}: only faces on planes, cylinders, cones, spheres and tori \
            are closed on in one call",f.name,f.surface.kind())))
    }
    f.outward(p).ok_or_else(|| KernelError::failed(format!("the face `{}` has no normal at {p:?}",f.name)))
}

/// Where the line through `p` along the unit `d` crosses the surface `s` within `reach` of `p + t d`,
/// the crossing nearest there, proved (`query::curve_surface`); none where it never does or lies
/// along it, the refusal where the reading was not proved.
fn hit(s: &Surface,p: V,d: V,t: f64,reach: f64,tol: f64) -> Result<Option<V>,KernelError> {
    use super::query::Meets;
    let line = Curve::Line {p,d};
    let near = line.point(t);
    match super::query::curve_surface(&line,[t-reach,t+reach],s,tol) {
        Meets::At(roots) => Ok(roots.into_iter().map(|(t,_)| line.point(t)).min_by(|x,y| distance(*x,near).total_cmp(&distance(*y,near)))),
        Meets::Along => Ok(None),
        Meets::Refused(why) => Err(why.into()),
    }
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

/// A use's curve on face `f`, its edge's ends at `ends`: a line of a plane's parameters where the
/// edge is a line (`line`) on a plane, else the edge inverted on the face's surface, each end read
/// on the turn of `near`'s there (the parameters of the use beside it, or of the edge it stands
/// for).
fn pcurve_on(f: &Face,line: bool,ends: [V;2],near: [Uv;2]) -> Pcurve {
    match f.surface {
        Surface::Plane(frame) if line => {
            let uv = |p: V| -> Uv { let [u,v,_] = frame.local(p); [u,v] };
            Pcurve::Line {a:uv(ends[0]),b:uv(ends[1])}
        }
        ref s => {
            let at = |k: usize| super::topo::unwrap(s.inverse(ends[k]),near[k],s.periods());
            Pcurve::Inverse {a:at(0),b:at(1)}
        }
    }
}

/// **The spine of a straight round** along the edge through `o` along the unit `d` between `faces`,
/// the ball of radius `r` standing in the material where `side` is 1 and in the void where −1:
/// where the two faces' surfaces moved `r` the ball's way meet (`Surface::offset`,
/// `ssi::intersect`), the line along the edge nearest it — between two planes, or a plane or a
/// cylinder and a cylinder along its ruling, the round a cylinder. A point of the spine, and each
/// face's outward normal where the round touches it (the same all along its contact). Refused where
/// the faces moved meet in no such line.
fn spine_of(b: &Brep,faces: [usize;2],o: V,d: V,side: f64,r: f64,tol: f64) -> Result<(V,[V;2]),KernelError> {
    let [fa,fb] = faces.map(|f| &b.faces()[f]);
    let moved = |f: &Face| f.surface.offset(if f.reversed { side*r } else { -side*r },tol).and_then(Offset::surface)
        .ok_or_else(|| KernelError::failed(format!("a round of {r} as wide as the face `{}` it rounds beside",f.name)));
    let refused = || KernelError::failed(format!("a round beside `{}` on a {} and `{}` on a {}: only rounds whose ball's centre runs along the \
        edge — between planes, or along a cylinder's ruling — are built in one call",fa.name,fa.surface.kind(),fb.name,
        fb.surface.kind()));
    let Ssi::Curves(spines) = super::ssi::intersect(&moved(fa)?,&moved(fb)?,tol) else { return Err(refused()) };
    let c = spines.into_iter().filter_map(|c| match c {
        Curve::Line {p,d:e} if norm(cross(e,d)) <= 1e-9 => Some(add(p,scale(e,dot(sub(o,p),e)))),
        _ => None,
    }).min_by(|x,y| distance(*x,o).total_cmp(&distance(*y,o))).ok_or_else(refused)?;
    Ok((c,[outward(fa,c)?,outward(fb,c)?]))
}

/// The edge where round `rd`'s cylinder, about the axis through `o` along its run, meets the plane
/// `(q, m)`, between the vertices `ends` at its angles `span` (from the contact on its first face,
/// increasing): a circle where the plane stands square to the axis, else an ellipse, the plane
/// section of a cylinder — its minor axis `r` along the plane square to the axis, its major `r /
/// cos φ` (`φ` the plane's lean from square), its parameter the cylinder's angle measured from
/// where its major axis stands.
#[allow(clippy::too_many_arguments)]
fn section(out: &mut super::topo::Editor,rd: &Round,o: V,plane: (V,V),ends: [VertexId;2],span: [f64;2],r: f64,tol: f64) -> Result<EdgeId,KernelError> {
    let (curve,t) = conic(rd,o,plane,span,r);
    for (k,&w) in ends.iter().enumerate() {
        let gap = distance(curve.point(t[k]),out[w].p);
        if gap > 1e3*tol { return Err(KernelError::failed(format!("a round's end, where its cylinder meets a plane, stands {gap:e} off its contact"))) }
    }
    Ok(out.edge(EdgeCurve::Curve(curve),t,ends))
}

/// The conic where the cylinder of radius `r` about round `rd`'s axis through `o` meets the plane
/// `(q, m)` (`section`), and its parameters at the cylinder's angles `span`: a circle on the
/// round's axes moved onto the plane where the plane stands square to the axis, else the ellipse,
/// its parameter the cylinder's angle less the angle its major axis stands at.
fn conic(rd: &Round,o: V,(q,m): (V,V),span: [f64;2],r: f64) -> (Curve,[f64;2]) {
    let z = rd.axes.z;
    let along = dot(z,m);
    let c = add(o,scale(z,dot(sub(q,o),m)/along));
    if 1.-along.abs() <= 1e-12 { return (Curve::Circle(Frame {o:c,..rd.axes},r),span) }
    // the circle's axes square to the axis, `y` in the plane and `xc` carried along the axis onto
    // it as the major axis
    let y = unit(cross(m,z));
    let xc = cross(y,z);
    let major = add(xc,scale(z,-dot(xc,m)/along));
    let start = around(-dot(xc,rd.axes.y).datan2(dot(xc,rd.axes.x)),0.,TAU);
    let x = unit(major);
    (Curve::Ellipse(Frame {o:c,x,y,z:cross(x,y)},r*norm(major),r),span.map(|a| start+a))
}

/// The plane a tube's corner's lone round ends in (`Close::Torus`): through the corner's centre,
/// of normal `2n − (n·d) d` — the plane `n` the conic lies in carried halfway in to the lone axis
/// `d`, where the tube touches the lone round's cylinder.
fn lone_end(centre: V,n: V,d: V) -> (V,V) { (centre,unit(sub(scale(n,2.),scale(d,dot(n,d))))) }

/// **A round run out on a face**: the edge where round `rd`'s cylinder, about the axis through
/// `o`, meets the surface `s` between the vertices `ends` on both. On a plane its section
/// (`section`); else the curve the two meet in, in closed form where the kernel has one through
/// both ends (`ssi::intersect`: a sphere or a cylinder about the round's axis), else traced through
/// the points where each of the cylinder's rulings between the two ends' angles crosses `s`
/// (`hit`, within `reach`) — each on it exactly, so the trace lies on both surfaces, nothing
/// fitted. Refused where a ruling between them misses `s`.
#[allow(clippy::too_many_arguments)]
fn run_out(out: &mut super::topo::Editor,rd: &Round,o: V,s: &Surface,ends: [VertexId;2],r: f64,reach: f64,tol: f64) -> Result<EdgeId,KernelError> {
    let frame = Frame {o,..rd.axes};
    let [a0,a1] = ends.map(|w| { let [x,y,_] = frame.local(out[w].p); y.datan2(x) });
    let (ends,span) = if a0 <= a1 { (ends,[a0,a1]) } else { ([ends[1],ends[0]],[a1,a0]) };
    if let Surface::Plane(fr) = *s { return section(out,rd,o,(fr.o,fr.z),ends,span,r,tol) }
    let [p0,p1] = ends.map(|w| out[w].p);
    let cylinder = Surface::Cylinder(frame,r);
    if let Ssi::Curves(cs) = super::ssi::intersect(&cylinder,s,tol) {
        let on = |c: &Curve,q: V| distance(c.point(c.inverse(q)),q) <= 1e3*tol;
        if let Some(c) = cs.into_iter().find(|c| on(c,p0) && on(c,p1)) {
            // the short way round a closed one
            let (ta,tz) = (c.inverse(p0),c.inverse(p1));
            let tz = c.period().map_or(tz,|pd| { let d = (tz-ta).rem_euclid(pd); ta+if d > 0.5*pd { d-pd } else { d } });
            return Ok(if ta <= tz { out.edge(EdgeCurve::Curve(c),[ta,tz],ends) }
                else { out.edge(EdgeCurve::Curve(c),[tz,ta],[ends[1],ends[0]]) })
        }
    }
    const STRETCHES: usize = 32;
    let mut along = dot(sub(p0,o),rd.axes.z);
    let mut pts = vec![p0];
    for i in 1..STRETCHES {
        let a = span[0]+(span[1]-span[0])*i as f64/STRETCHES as f64;
        let foot = frame.at([r*a.dcos(),r*a.dsin(),0.]);
        let q = hit(s,foot,rd.axes.z,along,reach,tol)?
            .ok_or_else(|| KernelError::failed(format!("a round run out on a {} leaves it between its contacts",s.kind())))?;
        along = dot(sub(q,o),rd.axes.z);
        pts.push(q);
    }
    pts.push(p1);
    let traced = super::geom::Traced::new(cylinder,s.clone(),pts,false);
    Ok(out.edge(EdgeCurve::Curve(Curve::Traced(std::sync::Arc::new(traced))),[0.,STRETCHES as f64],ends))
}

/// Loop `l` closed where a round runs out on its face `f`: between a use ending at one end of one
/// of `arcs` and the next starting at its other, that arc, its pcurve its inverse on `f`'s surface,
/// each end read beside the use it meets there.
fn closed_by(out: &Brep,l: Vec<Coedge>,arcs: &[EdgeId],f: &Face) -> Result<Vec<Coedge>,KernelError> {
    let mut closed = Vec::new();
    for (i,c) in l.iter().enumerate() {
        closed.push(c.clone());
        let next = &l[(i+1)%l.len()];
        let (to,from) = (out.ends(c)[1],out.ends(next)[0]);
        if to == from { continue }
        let e = arcs.iter().copied().find(|&e| { let v = out[e].v; v == [to,from] || v == [from,to] })
            .ok_or_else(|| KernelError::failed(format!("the face `{}` is left open where a round runs out on it",f.name)))?;
        let ed = &out[e];
        let beside = ed.v.map(|w| if w == to { out.uv_ends(f,c)[1] } else { out.uv_ends(f,next)[0] });
        let line = matches!(ed.curve,EdgeCurve::Curve(Curve::Line {..}));
        let pcurve = pcurve_on(f,line,ed.v.map(|w| out[w].p),beside);
        closed.push(Coedge {edge:e,reversed:ed.v[0] != to,pcurve});
    }
    Ok(closed)
}

/// `b` with `edges` (indices into `b.edges`) rounded to the radius `r`, to the tolerance `tol` (the
/// module's rules). Where they cannot be rounded as they stand, a face beside them the ball cannot
/// stand on (`narrow_face`) may be one the round swallows (`swallowed`).
pub fn rounded(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Result<Brep,KernelError> {
    // a face family's wall on its own exact net, as the balls roll on it (`fit::on_nets`): the
    // rounds' sides and the solid's faces one surface
    let b = &*super::fit::on_nets(b);
    rounded_as_given(b,edges,r,tol).or_else(|why| match narrow_face(b,edges,r,tol) {
        None => Err(why),
        Some((f,beside)) => swallowed(b,edges,f,&beside,r,tol).map_err(|not| not.saying(|not| format!("{why}; nor is it swallowed: {not}"))),
    })
}

/// A face the ball of radius `r` cannot stand on, the edges beside it rounded: the face, and the
/// face across each of its chosen edges. Where the face says so exactly (`stood_on`), the first the
/// ball stands on nowhere; else the first of the rest two of whose chosen edges, shared with two
/// other faces, stand nearer each other than `2r` somewhere (read at 17 points of each).
fn narrow_face(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Option<(usize,BTreeMap<usize,usize>)> {
    let uses = b.uses();
    let chosen: BTreeSet<usize> = edges.iter().copied().filter(|&e| e < b.edges().len()).collect();
    let points = |e: usize| { let ed = &b.edges()[e]; (0..=16).map(|k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/16.,b.vertices()))
        .collect::<Vec<V>>() };
    let near = |p: &[V],q: &[V]| p.iter().any(|&x| q.iter().any(|&y| distance(x,y) < 2.*r));
    // the faces across each chosen edge of each face
    let mut across: Vec<BTreeMap<usize,usize>> = vec![BTreeMap::new();b.faces().len()];
    for &e in &chosen {
        if let [x,y] = uses[e][..] { if x.face != y.face {
            across[x.face.index()].insert(e,y.face.index());
            across[y.face.index()].insert(e,x.face.index());
        } }
    }
    let read: Vec<Option<bool>> = across.iter().enumerate().map(|(f,beside)| stood_on(b,f,beside,r,tol)).collect();
    let narrow = |f: &usize| read[*f].is_none() && {
        let sides: Vec<(usize,Vec<V>)> = across[*f].iter().map(|(&e,&g)| (g,points(e))).collect();
        sides.iter().enumerate().any(|(i,(g,p))| sides[i+1..].iter().any(|(k,q)| k != g && near(p,q)))
    };
    let f = read.iter().position(|&held| held == Some(false)).or_else(|| (0..across.len()).find(narrow))?;
    Some((f,across.swap_remove(f)))
}

/// Whether a ball of radius `r` that keeps clear of the faces across face `f`'s chosen edges
/// (`beside`) stands on `f` anywhere, where that is read exactly: `f` a plane's convex polygon, each
/// of those faces a plane. A ball touching two planes whose normals stand `φ` apart touches each `r
/// tan(φ/2)` from the line they meet in, so it stands on what those bands along the chosen edges
/// leave of the polygon — more than a point of it.
fn stood_on(b: &Brep,f: usize,beside: &BTreeMap<usize,usize>,r: f64,tol: f64) -> Option<bool> {
    let normal = |g: usize| match b.faces()[g].surface {
        Surface::Plane(fr) => Some(if b.faces()[g].reversed { scale(fr.z,-1.) } else { fr.z }),
        _ => None,
    };
    let n = normal(f)?;
    let [ref walk] = b.faces()[f].loops[..] else { return None };
    // each side, walked with the face on its left: where it starts, the way into the face, and how
    // far in the ball touches it
    let sides: Vec<(V,V,f64)> = walk.iter().map(|c| {
        let ed = &b[c.edge];
        if !matches!(ed.curve,EdgeCurve::Curve(Curve::Line {..})) { return None }
        let [p,q] = b.ends(c).map(|v| b[v].p);
        let band = match beside.get(&c.edge.index()) {
            None => 0.,
            Some(&g) => { let m = normal(g)?; r*norm(sub(m,n))/norm(add(m,n)) }
        };
        Some((p,unit(cross(n,sub(q,p))),band))
    }).collect::<Option<_>>()?;
    let polygon: Vec<V> = sides.iter().map(|s| s.0).collect();
    if !sides.iter().all(|&(p,into,_)| polygon.iter().all(|&q| dot(sub(q,p),into) >= -tol)) { return None }
    let left = sides.iter().fold(polygon,|left,&(p,into,band)| super::offset::clipped(&left,&|q| dot(sub(q,p),into)-band));
    Some(left.iter().any(|&q| distance(q,left[0]) > tol))
}

/// **A face the round swallows**: a face `F` of `b` the ball cannot stand on (`narrow_face`;
/// `beside` the face across each of its chosen edges) — a corner broken by a flat thinner than the
/// round, or cut off by a triangle it does not reach, a taper's top narrower than the ball — is not
/// touched by a ball of radius `r` at all, or at one point: the ball rolls between the faces beside
/// it as they would meet without `F`, and passes clear of it. So `F` is deleted
/// (`defeature::deleted`, those faces run on until they meet), the edges where they meet, but any
/// an edge left sharp runs on along, rounded in place of `F`'s with the rest of `edges`, and the
/// answer kept only where `F` is gone from it: every point read along `F`'s edges stands clear of
/// the rounded solid's boundary, all on one side of it (out of it past a convex round, in it under
/// a concave one).
fn swallowed(b: &Brep,edges: &[usize],f: usize,beside: &BTreeMap<usize,usize>,r: f64,tol: f64) -> Result<Brep,KernelError> {
    use super::query::{Located,Place};
    use super::sew::middle;
    let name = &b.faces()[f].name;
    let solid = super::defeature::deleted(b,&[f],tol).map_err(|e| e.saying(|e| format!("`{name}` is not deleted: {e}")))?;
    // every other chosen edge, as it stands on the solid `F` is deleted from
    let located = Located::new(&solid,tol);
    // how far edge `g` of it passes from `at`, where through it
    let through = |g: usize,at: V| (located.edge_gap(g as u32,at) <= tol).then(|| located.nearest(g as u32,at).1).filter(|&d| d <= tol);
    let mut kept: Vec<usize> = Vec::new();
    for &e in edges.iter().filter(|e| !beside.contains_key(e)) {
        let at = middle(b,e);
        match (0..solid.edges().len()).filter_map(|g| Some((through(g,at)?,g))).min_by(|x,y| x.0.total_cmp(&y.0)) {
            Some((_,g)) => kept.push(g),
            None => return Err(KernelError::failed(format!("the edge through {at:?} is not on the solid `{name}` is deleted from"))),
        }
    }
    // the edges where the faces beside `F` meet now, each on two of their surfaces
    let surfaces: Vec<&Surface> = beside.values().collect::<BTreeSet<_>>().into_iter().map(|&g| &b.faces()[g].surface).collect();
    let bar = 1e3*tol;
    // an edge left sharp may run on along one of them, which then stays sharp whole
    let sharp: Vec<V> = (0..b.edges().len()).filter(|e| !edges.contains(e)).map(|e| middle(b,e)).collect();
    let met: Vec<usize> = (0..solid.edges().len()).filter(|&e| {
        let at = middle(&solid,e);
        surfaces.iter().filter(|s| s.implicit(at).abs() <= bar).count() >= 2
            && !(0..b.edges().len()).any(|g| distance(middle(b,g),at) <= bar)
            && !sharp.iter().any(|&p| through(e,p).is_some())
    }).collect();
    if met.is_empty() { return Err(KernelError::failed(format!("the faces beside `{name}` do not meet once it is deleted"))) }
    kept.extend(met);
    let out = rounded(&solid,&kept,r,tol)?;
    // `F` gone: read along each of its edges, clear of the result's boundary and on one side
    let located = Located::new(&out,tol);
    let mut places = b.faces()[f].loops.iter().flatten().flat_map(|c| {
        let ed = &b.edges()[c.edge.index()];
        (1..8).map(move |k| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*k as f64/8.,b.vertices()))
    }).map(|p| located.solid_place(p));
    let first = places.next();
    if first == Some(Place::On) || places.any(|p| Some(p) != first) {
        return Err(KernelError::failed(format!("a ball of radius {r} rolled where `{name}` was deleted still touches it")))
    }
    Ok(out)
}

fn rounded_as_given(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Result<Brep,KernelError> {
    if !(r > 0.) { return Err(KernelError::failed(format!("a round of radius {r}"))) }
    let mut edges: Vec<usize> = edges.to_vec();
    edges.sort_unstable();
    edges.dedup();
    if let Some(&e) = edges.iter().find(|&&e| e >= b.edges().len()) { return Err(KernelError::failed(format!("no edge {e} to round"))) }
    if edges.is_empty() { return Ok(b.clone()) }
    // the edges at each vertex the rounds reach, and whether all three of them are rounded
    let mut at: BTreeMap<VertexId,Vec<usize>> = BTreeMap::new();
    for (e,ed) in b.edges().iter().enumerate() { for v in ed.v { at.entry(v).or_default().push(e); } }
    let reached: BTreeSet<VertexId> = edges.iter().flat_map(|&e| b.edges()[e].v).collect();
    let whole = |v: &VertexId| { let es = &at[v]; es.len() == 3 && es.iter().all(|e| edges.binary_search(e).is_ok()) };
    // no two rounds meet, and some runs out: each rolled on its own, between any faces (an edge
    // closing on itself reaches its one vertex from both ends, and meets no other round there)
    let ends: usize = edges.iter().map(|&e| if b.edges()[e].v[0] == b.edges()[e].v[1] { 1 } else { 2 }).sum();
    if !reached.iter().all(whole) && reached.len() == ends {
        return rolled_in_turn(b,&edges,r,tol)
    }
    if let Some(&v) = reached.iter().find(|v| at[*v].len() != 3) {
        return Err(KernelError::failed(format!("rounds meeting at {:?}, where {} edges meet: only a corner of three edges is closed by its \
            rounds",b[v].p,at[&v].len())))
    }
    surgery(b,&edges,&at,&reached,r,tol)
}

/// `rounded` where no two of `edges` share a vertex: each rolled against the solid in turn.
fn rolled_in_turn(b: &Brep,edges: &[usize],r: f64,tol: f64) -> Result<Brep,KernelError> {
    // each edge picked by its middle, as it stands on the solid first given
    let middles: Vec<V> = edges.iter().map(|&e| { let ed = &b.edges()[e]; ed.point(0.5*(ed.t[0]+ed.t[1]),b.vertices()) }).collect();
    let mut solid = b.clone();
    for at in middles {
        let round = super::fillet::roll(&solid,at,r,super::geom::tolerance(solid.size()))?;
        let op = if round.concave { Op::Union } else { Op::Cut };
        // At the solid's own tolerance first: a coarse `tol` would make one of the round's contacts, or
        // of fine detail beside it. Refused, at `tol`, which joins the fitted piece to authored rims
        // loose to it (#1861); the first refusal is the one said.
        solid = match combined(&solid,&round.piece,op,0.) {
            Err(why) if why.kind != crate::Kind::Stopped => combined(&solid,&round.piece,op,tol)
                .map_err(|e| if e.kind == crate::Kind::Stopped { e } else { why })?,
            made => made?,
        };
    }
    Ok(solid)
}

/// The outward normals of a corner's three faces `ids` (at `p`), each a plane — a corner where
/// three rounds meet is closed between planes only — or why not.
fn corner_planes(b: &Brep,ids: &[usize],p: V) -> Result<BTreeMap<usize,V>,KernelError> {
    let mut faces = BTreeMap::new();
    for &f in ids {
        let face = &b.faces()[f];
        let Surface::Plane(fr) = face.surface else {
            return Err(KernelError::failed(format!("three rounds meeting beside a face `{}` on a {}: a corner where three meet is closed \
                between planes only",face.name,face.surface.kind())))
        };
        faces.insert(f,if face.reversed { scale(fr.z,-1.) } else { fr.z });
    }
    let n: Vec<V> = faces.values().copied().collect();
    if !(dot(n[0],cross(n[1],n[2])).abs() > 1e-9) { return Err(KernelError::failed(format!("the corner at {p:?} has two of its faces parallel"))) }
    Ok(faces)
}

fn surgery(b: &Brep,edges: &[usize],at: &BTreeMap<VertexId,Vec<usize>>,reached: &BTreeSet<VertexId>,r: f64,tol: f64)
    -> Result<Brep,KernelError> {
    let is_round = |e: usize| edges.binary_search(&e).is_ok();
    let uses = b.uses();
    // how far along a line a crossing is looked for
    let reach = b.size();
    // each round's faces, directions and convexity
    let mut rounds: Vec<Round> = Vec::new();
    for &e in edges {
        let ed = &b.edges()[e];
        let (p0,p1) = (b[ed.v[0]].p,b[ed.v[1]].p);
        if !matches!(ed.curve,EdgeCurve::Curve(Curve::Line {..})) {
            return Err(KernelError::failed(format!("a round along an edge from {p0:?} to {p1:?} that is no line: only straight edges are \
                rounded in one call")))
        }
        let [ua,ub] = match uses[e][..] { [a,b] if a.face != b.face => [a,b],_ => return Err(KernelError::failed(format!("the edge from {p0:?} to {p1:?} \
            bounds {} uses of faces, not two faces",uses[e].len()))) };
        let len = distance(p0,p1);
        if !(len > tol) { return Err(KernelError::failed(format!("a round along an edge of no length at {p0:?}"))) }
        let d = scale(sub(p1,p0),1./len);
        // across from the edge into each face: its interior is on the left of a use, seen from outside
        let faces = [ua.face.index(),ub.face.index()];
        let mut across = [[0.;3];2];
        let mut at_edge = [[0.;3];2];
        for (k,u) in [ua,ub].into_iter().enumerate() {
            let (fi,li,ci) = (u.face.index(),u.lp,u.at);
            at_edge[k] = outward(&b.faces()[fi],p0)?;
            let along = if b.faces()[fi].loops[li][ci].reversed { scale(d,-1.) } else { d };
            across[k] = unit(cross(at_edge[k],along));
        }
        let convex = dot(across[0],at_edge[1]) < 0.;
        if !(norm(cross(across[0],across[1])) > 1e-9) {
            return Err(KernelError::failed(format!("the faces `{}` and `{}` meet along {p0:?}–{p1:?} tangent or folded flat: no ball rounds them",
                b.faces()[faces[0]].name,b.faces()[faces[1]].name)))
        }
        // from the spine toward each contact: along each face's outward normal there at a convex
        // edge, the ball inside the material; against it at a concave one, the ball in the void
        let side = if convex { 1. } else { -1. };
        let (spine,normals) = spine_of(b,faces,p0,d,side,r,tol)?;
        let (x,to_b) = (scale(normals[0],side),scale(normals[1],side));
        // the axis turned so the arc runs the positive way from `x` to the other contact
        let z = if dot(to_b,cross(d,x)) < 0. { scale(d,-1.) } else { d };
        let y = cross(z,x);
        let turn = dot(to_b,y).datan2(dot(to_b,x));
        rounds.push(Round {edge:e,faces,normals,d,convex,axes:Frame {o:[0.;3],x,y,z},turn,spine});
    }
    // the new boundary: untouched vertices kept; each corner's rounds touching its faces where
    // their contacts end
    let mut out = Brep::editor();
    let mut kept_vertex: BTreeMap<VertexId,VertexId> = BTreeMap::new();
    for (v,vx) in b.vertices().iter().enumerate() {
        let vid = VertexId::new(v);
        if !reached.contains(&vid) { let id = out.copy_vertex(vx); kept_vertex.insert(vid,id); }
    }
    let mut corners: BTreeMap<VertexId,Corner> = BTreeMap::new();
    let mut touched: Vec<VertexId> = Vec::new();
    for &v in reached {
        let p = b[v].p;
        let here: Vec<usize> = (0..rounds.len()).filter(|&k| b.edges()[rounds[k].edge].v.contains(&v)).collect();
        // one round of the other convexity from the rest, where three meet
        let lone = here.iter().copied().find(|&k| here.iter().filter(|&&j| rounds[j].convex == rounds[k].convex).count() == 1)
            .filter(|_| here.len() == 3);
        if lone.is_none() && here.iter().any(|&k| rounds[k].convex != rounds[here[0]].convex) {
            return Err(KernelError::failed(format!("convex and concave rounds meeting at {p:?}, where an edge stays sharp: a corner between \
                them is closed only where all three of its edges are rounded")))
        }
        // the three faces there, planes where three rounds meet
        let ids: Vec<usize> = at[&v].iter().flat_map(|&e| uses[e].iter().map(|u| u.face.index())).collect::<BTreeSet<_>>().into_iter().collect();
        if ids.len() != 3 { return Err(KernelError::failed(format!("the corner at {p:?} lies between {} faces, not three",ids.len()))) }
        let faces = if here.len() == 3 { corner_planes(b,&ids,p)? } else { BTreeMap::new() };
        // the centre `r` inside each face a round lies beside at a convex corner, outside at a
        // concave one
        let side = |k: usize| if rounds[k].convex { -1. } else { 1. };
        let sign = side(here.iter().copied().find(|&k| Some(k) != lone).expect("a round meeting another"));
        let level = |f: usize| dot(faces[&f],p)+sign*r;
        let (centre,close) = match (lone,&here[..]) {
            (Some(lone),_) => {
                // the lone round's faces, and the face the pair share
                let [fa,fb] = rounds[lone].faces;
                let shared = ids.iter().copied().find(|f| !rounds[lone].faces.contains(f)).expect("a corner of three faces");
                let nf = faces[&shared];
                // the conic the pair's ball runs on has semi-axes `2r` and `2r / cos ψ`, `ψ` the lone
                // axis's lean from the shared face's normal, and bends tightest `2r cos ψ` round: the
                // tube of radius `r` about it folds on itself where the lean reaches 60°
                if !super::geom::tube_regular(2.*r*dot(rounds[lone].d,nf).abs(),r) {
                    return Err(KernelError::failed(format!("convex and concave rounds meeting at {p:?}, `{}` and `{}` leaning to `{}` by 60° or \
                        more: the pair's ball would roll round the one round on a pipe folding on itself",b.faces()[fa].name,
                        b.faces()[fb].name,b.faces()[shared].name)))
                }
                // the lone round's axis where it meets the plane of the pair's spines: `r` off the
                // shared face the pair's way, `r` off each of its own faces its own way
                let centre = super::ssi::solve3([faces[&fa],faces[&fb],nf],[level(fa)-2.*sign*r,level(fb)-2.*sign*r,level(shared)]);
                (centre,Close::Torus {lone,shared,n:nf})
            }
            (None,[_,_,_]) => (super::ssi::solve3([0,1,2].map(|i| faces[&ids[i]]),[0,1,2].map(|i| level(ids[i]))),Close::Ball),
            (None,&[j,k]) => {
                // the face both lie beside; both spines lie in it moved by `r`, so they cross
                let shared = rounds[j].faces.into_iter().find(|f| rounds[k].faces.contains(f))
                    .ok_or_else(|| KernelError::failed(format!("the rounds meeting at {p:?} lie beside no face together")))?;
                let sharp = at[&v].iter().copied().find(|&e| !is_round(e)).expect("a corner of three edges, two rounded");
                let (centre,gap) = crossing(rounds[j].spine,rounds[j].d,rounds[k].spine,rounds[k].d)
                    .ok_or_else(|| KernelError::failed(format!("the rounds meeting at {p:?} run parallel")))?;
                if gap > 1e3*tol { return Err(KernelError::failed(format!("the rounds meeting at {p:?} pass {gap:e} apart: they meet in no mitre"))) }
                let away = |k: usize| if b.edges()[rounds[k].edge].v[0] == v { rounds[k].d } else { scale(rounds[k].d,-1.) };
                let pair = if rounds[j].turn <= rounds[k].turn { [j,k] } else { [k,j] };
                (centre,Close::Mitre {sharp,shared,m:unit(sub(away(j),away(k))),pair})
            }
            (None,&[k]) => {
                let rd = &rounds[k];
                let face = ids.iter().copied().find(|f| !rd.faces.contains(f)).expect("a corner of three faces");
                if dot(rd.d,outward(&b.faces()[face],p)?).abs() <= 1e-9 {
                    return Err(KernelError::failed(format!("a round ending at {p:?} runs along `{}`, never out on it",b.faces()[face].name)))
                }
                (add(rd.spine,scale(rd.d,dot(sub(p,rd.spine),rd.d))),Close::End {face})
            }
            _ => unreachable!("a corner of three edges"),
        };
        // each round's point on its axis: the centre, but for each of the pair at a tube's corner the
        // point where its spine touches the conic, `2r` across from the lone round's axis toward the
        // face `g` beside it alone — `centre + 2r (n_g − d (n·n_g) / (n·d))`, carried along the
        // axis `d` to stay level with the centre over the shared face `n` (along nothing where `g`
        // stands square to it)
        let axis = here.iter().map(|&k| (k,match close {
            Close::Torus {lone,shared,n} if k != lone => {
                let (ng,d) = (faces[&rounds[k].far(shared)],rounds[lone].d);
                add(centre,scale(sub(ng,scale(d,dot(n,ng)/dot(n,d))),2.*sign*r))
            }
            _ => centre,
        })).collect();
        let mut corner = Corner {centre,here,axis,touches:BTreeMap::new(),close};
        // each face beside a round touched where its contact meets the plane the run ends in, or
        // the face it runs out on — a mitre's second round on the first's far face (where two
        // corners' balls are one — a plate rounded to half its thickness — they touch a face they
        // share at one vertex)
        for &k in &corner.here {
            let rd = &rounds[k];
            for (f,nf) in rd.faces.into_iter().zip(rd.normals) {
                // a point of the contact on `f`, which runs along the round
                let from = sub(corner.axis[&k],scale(nf,side(k)*r));
                let cut = |(q,m): (V,V)| {
                    if dot(rd.d,m).abs() <= 1e-9 { return Err(KernelError::failed(format!("a round ending at {p:?} runs along the plane it ends in"))) }
                    Ok(meet(from,rd.d,(q,m)))
                };
                let onto = |face: usize| hit(&b.faces()[face].surface,from,rd.d,dot(sub(p,from),rd.d),reach,tol)?.ok_or_else(|| KernelError::failed(format!("a round ending at {p:?} never meets `{}`: it does not run out on it",b.faces()[face].name)));
                let q = match corner.close {
                    Close::Torus {lone,n,..} if k == lone => cut(lone_end(corner.centre,n,rd.d))?,
                    Close::Ball | Close::Torus {..} => cut((corner.axis[&k],rd.d))?,
                    Close::Mitre {shared,pair:[first,second],..} if k == second && f != shared => onto(rounds[first].far(shared))?,
                    Close::Mitre {m,..} => cut((corner.centre,m))?,
                    Close::End {face} => onto(face)?,
                };
                let same = touched.iter().copied().find(|&w| distance(out[w].p,q) <= tol);
                let w = same.unwrap_or_else(|| { let w = out.vertex(q); touched.push(w); w });
                let shared = matches!(corner.close,Close::Torus {shared,..} if shared == f);
                if !shared && corner.on(f).is_some_and(|was| was != w) {
                    return Err(KernelError::failed(format!("the rounds meeting at {p:?} touch `{}` at two points",b.faces()[f].name)))
                }
                corner.touches.insert((k,f),w);
            }
        }
        // a mitre's sharp edge ends where its second round's contact meets it, on its curve
        if let Close::Mitre {sharp,shared,pair:[_,second],..} = corner.close {
            let q = out[corner.touches[&(second,rounds[second].far(shared))]].p;
            if let EdgeCurve::Curve(ref c) = b.edges()[sharp].curve {
                let gap = distance(c.point(c.inverse(q)),q);
                if gap > 1e3*tol {
                    return Err(KernelError::failed(format!("the rounds meeting at {p:?} end {gap:e} off the edge they leave sharp: they do not close")))
                }
            }
        }
        corners.insert(v,corner);
    }
    // the edges kept, those a corner reached ending where the rounds touch them now (a mitre's
    // sharp edge, the edges a run ends between), along the same curve
    let mut kept_edge: BTreeMap<usize,EdgeId> = BTreeMap::new();
    for (e,ed) in b.edges().iter().enumerate() {
        if is_round(e) { continue }
        kept_edge.insert(e,EdgeId::new(out.edges().len()));
        if ed.v.iter().all(|w| !corners.contains_key(w)) {
            out.copy_edge(ed,ed.v.map(|v| kept_vertex[&v]));
            continue
        }
        let ends = ed.v.map(|w| match corners.get(&w) {
            None => kept_vertex[&w],
            Some(c) => match c.close {
                Close::Mitre {sharp,shared,pair:[_,second],..} if sharp == e => c.touches[&(second,rounds[second].far(shared))],
                _ => uses[e].iter().find_map(|u| c.on(u.face.index())).expect("a sharp edge beside a round"),
            },
        });
        let (was,now) = (ed.v.map(|w| b[w].p),ends.map(|w| out[w].p));
        let held = || KernelError::failed(format!("a round of {r} is larger than the faces beside the edge from {:?} to {:?} can hold: it \
            takes the edge, which it leaves sharp, to nothing",was[0],was[1]));
        match ed.curve {
            EdgeCurve::Curve(Curve::Line {..}) => {
                let len = distance(now[0],now[1]);
                if !(dot(sub(now[1],now[0]),sub(was[1],was[0])) > tol*distance(was[0],was[1])) { return Err(held()) }
                out.edge(EdgeCurve::Curve(Curve::Line {p:now[0],d:scale(sub(now[1],now[0]),1./len)}),[0.,len],ends);
            }
            EdgeCurve::Curve(ref c) => {
                // each end a corner moved read on the curve, on the turn of the end it was
                let mut t = ed.t;
                for k in 0..2 {
                    if !corners.contains_key(&ed.v[k]) { continue }
                    let s = c.inverse(now[k]);
                    t[k] = c.period().map_or(s,|pd| s+pd*((ed.t[k]-s)/pd).round());
                    let gap = distance(c.point(t[k]),now[k]);
                    if gap > 1e3*tol { return Err(KernelError::failed(format!("a round ends {gap:e} off the edge from {:?} to {:?}",was[0],was[1]))) }
                }
                if !(t[1]-t[0] > 0.) || distance(now[0],now[1]) <= tol && ends[0] != ends[1] { return Err(held()) }
                out.edge(ed.curve.clone(),t,ends);
            }
            EdgeCurve::Degenerate => return Err(KernelError::failed(format!("a degenerate edge at {:?} a round ends at",was[0]))),
        }
    }
    // each round's contact lines on its two faces, each with its use's curve in the face's
    // parameters, and the edges at its two ends, each from the touch on its first face to the
    // other's: an arc, a mitre's ellipse (and past it a second round's run out on the face beyond),
    // or its end on the face it runs out on
    let mut contact: BTreeMap<(usize,usize),(EdgeId,Pcurve)> = BTreeMap::new();
    let mut arcs: Vec<[Vec<EdgeId>;2]> = Vec::new();
    let mut mitres: BTreeMap<VertexId,EdgeId> = BTreeMap::new();
    let mut runs_out: BTreeMap<usize,Vec<EdgeId>> = BTreeMap::new();
    // a round whose corners' balls are one has no length: it vanishes, its arc at either end the
    // same edge, and its faces' loops go straight on past it (an upright edge of a plate rounded to
    // half its thickness)
    let mut gone: BTreeSet<usize> = BTreeSet::new();
    for (k,rd) in rounds.iter().enumerate() {
        let ed = &b.edges()[rd.edge];
        let [c0,c1] = ed.v.map(|v| &corners[&v]);
        if matches!((&c0.close,&c1.close),(Close::Ball,Close::Ball)) && distance(c0.centre,c1.centre) <= tol {
            gone.insert(rd.edge);
            let arc = out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:c0.centre,..rd.axes},r)),[0.,rd.turn],
                [c0.touches[&(k,rd.faces[0])],c0.touches[&(k,rd.faces[1])]]);
            arcs.push([vec![arc],vec![arc]]);
            continue
        }
        for (f,&u) in rd.faces.into_iter().zip(&uses[rd.edge]) {
            let (fi,li,ci) = (u.face.index(),u.lp,u.at);
            debug_assert_eq!(f,fi);
            let (a,z) = (c0.touches[&(k,f)],c1.touches[&(k,f)]);
            let (pa,pz) = (out[a].p,out[z].p);
            if !(dot(sub(pz,pa),rd.d) > tol) {
                return Err(KernelError::failed(format!("a round of {r} along {:?}–{:?} is larger than the face `{}` can hold: its contact runs \
                    past the corners",b[ed.v[0]].p,b[ed.v[1]].p,b.faces()[f].name)))
            }
            let e = out.edge(EdgeCurve::Curve(Curve::Line {p:pa,d:unit(sub(pz,pa))}),[0.,distance(pa,pz)],[a,z]);
            // read on the turn the edge it stands for was
            let face = &b.faces()[f];
            let near = ed.t.map(|t| face.loops[li][ci].pcurve.at(t,ed,&face.surface,b.vertices()));
            contact.insert((rd.edge,f),(e,pcurve_on(face,true,[pa,pz],near)));
        }
        let mut ends: [Vec<EdgeId>;2] = [vec![],vec![]];
        for (end,&v) in ed.v.iter().enumerate() {
            let c = &corners[&v];
            let touches = [c.touches[&(k,rd.faces[0])],c.touches[&(k,rd.faces[1])]];
            ends[end] = match c.close {
                // where the tube touches its cylinder: a circle square to the axis, or an ellipse
                Close::Torus {lone,n,..} if lone == k =>
                    vec![section(&mut out,rd,c.centre,lone_end(c.centre,n,rd.d),touches,[0.,rd.turn],r,tol)?],
                Close::Ball | Close::Torus {..} =>
                    vec![out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:c.axis[&k],..rd.axes},r)),[0.,rd.turn],touches)],
                Close::Mitre {shared,m,pair:[first,second],..} => {
                    // the ellipse, the first round's section by the mitre from its touch on the face
                    // both lie beside to its far one, built by the first of the two to reach it
                    let mitre = match mitres.get(&v) {
                        Some(&e) => e,
                        None => {
                            let fr = &rounds[first];
                            let e = section(&mut out,fr,c.centre,(c.centre,m),fr.faces.map(|f| c.touches[&(first,f)]),[0.,fr.turn],r,tol)?;
                            mitres.insert(v,e);
                            e
                        }
                    };
                    // past it, the second round out on the first's far face, to its own contact
                    let wall = rounds[first].far(shared);
                    let run = [c.touches[&(first,wall)],c.touches[&(second,rounds[second].far(shared))]];
                    if k == first || run[0] == run[1] { vec![mitre] } else {
                        let e = run_out(&mut out,rd,c.axis[&k],&b.faces()[wall].surface,run,r,reach,tol)?;
                        runs_out.entry(wall).or_default().push(e);
                        if rd.faces[0] == shared { vec![mitre,e] } else { vec![e,mitre] }
                    }
                }
                Close::End {face} => {
                    let e = run_out(&mut out,rd,c.axis[&k],&b.faces()[face].surface,touches,r,reach,tol)?;
                    runs_out.entry(face).or_default().push(e);
                    vec![e]
                }
            };
        }
        arcs.push(ends);
    }
    // each tube: its foot on the face the pair share, the conic moved `r` onto that face from where
    // the pair beside the lone round's first face touches it to where the other does, which that
    // face's loop takes; and its patch between the lone round's end (where the tube touches the
    // lone round's cylinder: on a torus `v = π`, on a tube about an ellipse a curve its `v` turns
    // along, inverted), the pair's end circles (lines of `u` at the conic's ends) and its foot (a
    // line of `v`, a quarter turn round the tube toward the shared face), its material on the
    // pair's side
    let mut tori: Vec<(Face,Vec<FaceId>)> = Vec::new();
    for (&v,c) in &corners {
        let Close::Torus {lone,shared,n:nf} = c.close else { continue };
        let rd = &rounds[lone];
        let pair = |f: usize| c.here.iter().copied().find(|&k| rounds[k].faces.contains(&f) && k != lone).expect("a pair round");
        let pairs = rd.faces.map(pair);
        let convex = rounds[pairs[0]].convex;
        let sign = if convex { -1. } else { 1. };
        let [t0,t1] = rd.faces.map(|f| c.touches[&(lone,f)]);
        let [g0,g1] = pairs.map(|k| c.touches[&(k,shared)]);
        let (spine,[u0,u1]) = conic(rd,c.centre,(c.centre,nf),[0.,rd.turn],2.*r);
        let (Curve::Circle(frame,_) | Curve::Ellipse(frame,..)) = spine else { unreachable!("a plane section of a cylinder is a conic") };
        let foot = spine.moved(&super::geom::Rigid {t:scale(nf,-sign*r),..super::geom::Rigid::identity()});
        for (u,w) in [(u0,g0),(u1,g1)] {
            let gap = distance(foot.point(u),out[w].p);
            if gap > 1e3*tol { return Err(KernelError::failed(format!("a corner's foot, its conic moved onto the face it stands on, stands {gap:e} \
                off the pair's touch there"))) }
        }
        let foot = out.edge(EdgeCurve::Curve(foot),[u0,u1],[g0,g1]);
        runs_out.entry(shared).or_default().push(foot);
        let surface = Surface::tube(frame,spine,r);
        let down = if -sign*dot(nf,frame.z) > 0. { PI/2. } else { 1.5*PI };
        // the lone round's touches round the tube from its spine, beside `v = π` (on it, on a torus)
        let inner = |w: VertexId| around(surface.inverse(out[w].p)[1],0.,TAU);
        let end = |k: usize| arcs[k][usize::from(b.edges()[rounds[k].edge].v[1] == v)][0];
        let uv: BTreeMap<VertexId,Uv> = BTreeMap::from([(t0,[u0,inner(t0)]),(t1,[u1,inner(t1)]),(g0,[u0,down]),(g1,[u1,down])]);
        let walk = |e: EdgeId,from: VertexId| {
            let ed = &out[e];
            Coedge {edge:e,reversed:ed.v[0] != from,pcurve:Pcurve::Inverse {a:uv[&ed.v[0]],b:uv[&ed.v[1]]}}
        };
        let mut l = vec![walk(end(lone),t0),walk(end(pairs[1]),t1),walk(foot,g1),walk(end(pairs[0]),g0)];
        let at = [uv[&t0],uv[&t1],uv[&g1],uv[&g0]];
        let area: f64 = (0..4).map(|i| { let (p,q) = (at[i],at[(i+1)%4]); p[0]*q[1]-p[1]*q[0] }).sum();
        let reversed = !convex;
        if (area > 0.) == reversed { l = reverse_loop(l); }
        let mut parents: Vec<FaceId> = [rd.faces[0],rd.faces[1],shared].into_iter().map(FaceId::new).collect();
        parents.sort();
        parents.dedup();
        tori.push((Face {surface,reversed,loops:vec![l],name:"corner".into()},parents));
    }
    // the faces: each use of a rounded edge walked along its contact line instead, in the same
    // sense, and past a round that vanished; each edge a corner shortened along its line, and where
    // a round runs out on a face, its arc between the two edges it ends between. A face whose loop
    // closes on itself with no area — two contact lines between the same two vertices, the side of
    // a plate rounded to half its thickness — is gone, and the two rounds either side of it meet
    // along the one line
    let mut same: BTreeMap<EdgeId,EdgeId> = BTreeMap::new();
    let mut history: Vec<FaceSource> = Vec::new();
    for (fi,f) in b.faces().iter().enumerate() {
        let mut loops: Vec<Vec<Coedge>> = f.loops.iter().map(|l| l.iter().filter(|c| !gone.contains(&c.edge.index()))
            .map(|c| match contact.get(&(c.edge.index(),fi)) {
                Some((e,pc)) => Coedge {edge:*e,reversed:c.reversed,pcurve:pc.clone()},
                None if b[c.edge].v.iter().any(|w| corners.contains_key(w)) => {
                    let e = kept_edge[&c.edge.index()];
                    // each end read on the turn the use's own end was on
                    let (now,was) = (&out[e],&b[c.edge]);
                    let line = matches!(now.curve,EdgeCurve::Curve(Curve::Line {..}));
                    let near = was.t.map(|t| c.pcurve.at(t,was,&f.surface,b.vertices()));
                    let pcurve = pcurve_on(f,line,now.v.map(|w| out[w].p),near);
                    Coedge {edge:e,reversed:c.reversed,pcurve}
                }
                None => Coedge {edge:kept_edge[&c.edge.index()],..c.clone()},
            }).collect()).collect();
        if let Some(ends) = runs_out.get(&fi) {
            loops = loops.into_iter().map(|l| closed_by(out.as_brep(),l,ends,f)).collect::<Result<_,_>>()?;
        }
        let closed_on_itself = |l: &[Coedge]| match l {
            [x,y] => {
                let (ex,ey) = (&out[x.edge],&out[y.edge]);
                (ex.v == ey.v || ex.v == [ey.v[1],ey.v[0]])
                    && [ex,ey].iter().all(|e| matches!(e.curve,EdgeCurve::Curve(Curve::Line {..})))
            }
            _ => false,
        };
        if loops.iter().any(Vec::is_empty) {
            return Err(KernelError::failed(format!("the face `{}` is rounded away to nothing",f.name)))
        }
        if loops.iter().any(|l| closed_on_itself(l)) {
            if loops.len() > 1 {
                return Err(KernelError::failed(format!("the face `{}` is rounded to nothing along one of its loops and not another",f.name)))
            }
            same.insert(loops[0][1].edge,loops[0][0].edge);
            continue
        }
        out.face(Face {loops,..f.clone()});
        history.push(FaceSource::From {operand:0,face:FaceId::new(fi)});
    }
    // each round's cylinder: its end at its first corner, far contact, its end at the other walked
    // back, near contact back — counter-clockwise in its parameters where the run's sense and the
    // arc's agree, its material inside at a convex edge. An arc on a sphere or square to the spine
    // is a line of its parameters; any other end (a mitre's ellipse, a run's on a face) its curve
    // inverted, its ends at their angles from the touch on the first face (`u = 0`) toward the
    // other's (`u = turn`)
    for (k,rd) in rounds.iter().enumerate() {
        if gone.contains(&rd.edge) { continue }
        let ed = &b.edges()[rd.edge];
        // from the first corner's point on the axis
        let frame = Frame {o:corners[&ed.v[0]].axis[&k],..rd.axes};
        let (la,lb) = (contact[&(rd.edge,rd.faces[0])].0,contact[&(rd.edge,rd.faces[1])].0);
        let uv = |w: VertexId| -> Uv { let [x,y,z] = frame.local(out[w].p); [y.datan2(x),z] };
        // its end at the first corner, the far contact, its end at the other back, the near contact
        // back: each edge walked on from where the last ended, a line or an arc square to the spine a
        // line of the cylinder's parameters
        let mut l = Vec::new();
        let mut tip = out[la].v[0];
        for &e in arcs[k][0].iter().chain([&lb]).chain(arcs[k][1].iter().rev()).chain([&la]) {
            let ed = &out[e];
            let (a,b) = (uv(ed.v[0]),uv(ed.v[1]));
            let pcurve = match ed.curve {
                EdgeCurve::Curve(Curve::Line {..} | Curve::Circle(..)) => Pcurve::Line {a,b},
                _ => Pcurve::Inverse {a,b},
            };
            let c = Coedge {edge:e,reversed:ed.v[0] != tip,pcurve};
            tip = out.ends(&c)[1];
            l.push(c);
        }
        let va = out[la].v.map(|w| uv(w)[1]);
        let reversed = !rd.convex;
        if (va[1] > va[0]) == reversed { l = reverse_loop(l); }
        out.face(Face {surface:Surface::Cylinder(frame,r),reversed,loops:vec![l],name:"round".into()});
        history.push(FaceSource::Generated {parents:rd.faces.into_iter().map(FaceId::new).collect()});
    }
    for (face,parents) in tori {
        out.face(face);
        history.push(FaceSource::Generated {parents});
    }
    // each corner's sphere where three rounds meet: its frame's poles and seam turned away from the
    // triangle, which stands about `u = π` on its equator; the three arcs walked end to start
    for (&v,ball) in corners.iter().filter(|(_,c)| matches!(c.close,Close::Ball)) {
        let middle = unit(ball.touches.values().fold([0.;3],|s,&t| add(s,sub(out[t].p,ball.centre))));
        let frame = Frame::new(ball.centre,Frame::about(ball.centre,middle).x,scale(middle,-1.));
        let sphere = Surface::Sphere(frame,r);
        // each arc's use, from one touch to the other, in its edge's sense
        let arc_of = |k: usize| { let end = usize::from(b.edges()[rounds[k].edge].v[1] == v); arcs[k][end][0] };
        let mut walk: Vec<(EdgeId,bool)> = vec![(arc_of(ball.here[0]),false)];
        let mut left: Vec<EdgeId> = ball.here[1..].iter().map(|&k| arc_of(k)).collect();
        let mut tip = out[walk[0].0].v[1];
        while !left.is_empty() {
            let i = left.iter().position(|&e| out[e].v.contains(&tip)).ok_or_else(|| KernelError::failed("a corner's arcs do not close"))?;
            let e = left.remove(i);
            let rev = out[e].v[1] == tip;
            tip = out[e].v[usize::from(!rev)];
            walk.push((e,rev));
        }
        // each use's ends on the sphere, and where it starts
        let (mut l,corners): (Vec<Coedge>,Vec<Uv>) = walk.iter().map(|&(e,rev)| {
            let ends = out[e].v.map(|w| sphere.inverse(out[w].p));
            (Coedge {edge:e,reversed:rev,pcurve:Pcurve::Inverse {a:ends[0],b:ends[1]}},ends[usize::from(rev)])
        }).unzip();
        // the triangle's turn in the sphere's parameters, from its corners
        let area: f64 = (0..3).map(|i| { let (p,q) = (corners[i],corners[(i+1)%3]); p[0]*q[1]-p[1]*q[0] }).sum();
        let reversed = !rounds[ball.here[0]].convex;
        if (area > 0.) == reversed { l = reverse_loop(l); }
        let mut parents: Vec<FaceId> = ball.here.iter().flat_map(|&k| rounds[k].faces).map(FaceId::new).collect();
        parents.sort();
        parents.dedup();
        out.face(Face {surface:sphere,reversed,loops:vec![l],name:"corner".into()});
        history.push(FaceSource::Generated {parents});
    }
    // each line a face closed on itself left used by the round beside it as the other's, its
    // pcurve's ends in that edge's order where it runs the other way (a contact's pcurve is a line)
    let flipped: BTreeMap<EdgeId,(EdgeId,bool)> = same.iter().map(|(&old,&new)| (old,(new,out[new].v != out[old].v))).collect();
    let mut bad_pcurve = false;
    out.map_coedges(|_,_,_,c| {
        let Some(&(e,flip)) = flipped.get(&c.edge) else { return };
        if flip {
            let Some(turned) = c.pcurve.turned() else { bad_pcurve = true; return };
            c.reversed = !c.reversed;
            c.pcurve = turned;
        }
        c.edge = e;
    });
    if bad_pcurve { return Err(KernelError::failed("a round's contact laid by a curve of its own")) }
    out.set_history(history);
    if !(gone.is_empty() && same.is_empty()) { out.compacted(); }
    out.finish_checked(tol).map(super::query::certify_shells).map_err(|e| e.saying(|e| format!("the rounded solid: {e}")))
}
