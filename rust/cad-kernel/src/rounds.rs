//! **Edges rounded together, the kernel placing every piece**: `rounded(b, edges, r, tol)` rounds a
//! set of a solid's edges to the radius `r` in one call. Where the edges are straight, between
//! planes, and every vertex they reach has three edges, the solid is built anew by surgery on its
//! boundary — nothing intersected, nothing fitted:
//!
//! - each edge's round is a **cylinder** about its spine, the edge carried `s = r / tan(θ/2)` along
//!   each face (θ the angle between the faces, spanned the way the ball stands: inside the material
//!   at a convex edge, in the void at a concave one) and `r` off both planes;
//! - each face keeps its loops, each rounded edge's use replaced by the round's **contact line** on
//!   the face, between where its run ends at the corners at its two ends;
//! - each corner is closed by how many of its three edges are rounded (`Close`). All three, of one
//!   convexity: a **sphere** about the ball touching its three faces, its triangle bounded by the
//!   three rounds' arcs where they end — each spine runs through that ball's centre, so each round
//!   ends in the plane through it square to its edge, on a great circle of the ball. Two, the
//!   third edge sharp: the two runs go on past the corner to a **mitre**, the plane bisecting the
//!   two faces beside them alone, meeting along the ellipse their cylinders cross in there, the
//!   sharp edge shortened to where both contacts meet it. One: the run **runs out** on the plane of
//!   the third face, its end the cylinder's section there (a circle or an ellipse), which that face
//!   takes between the two sharp edges it shortens. All three, one of them of the other convexity
//!   from the pair beside the face they share: the pair's ball rolls round the lone round on a
//!   **pipe** of radius `r` about the conic its centre runs on, `r` off the shared face and `2r`
//!   from the lone axis — a circle where the lone round's faces stand square to the shared face
//!   (the pipe a torus of radii `2r` and `r`), an ellipse where they lean (a drafted boss, #1076)
//!   — whose foot the shared face keeps.
//!
//! What the surgery cannot build is refused by name: a face no plane carries, an edge no line does,
//! a vertex of other than three edges, convex and concave edges at a vertex one of whose edges stays
//! sharp, or where the lone round leans 60° or more from the shared face's normal (the pipe would
//! fold on itself), a mitre between faces meeting the shared one at different angles (their
//! cylinders meet in no plane), and a round the faces beside it cannot hold (a contact line run
//! past its corners, a sharp edge it ends on shortened to nothing). Where two corners' balls are
//! one, the round between them vanishes, and a face its rounds close to no area is gone (a plate
//! rounded to half its thickness). Edges of which no two share a vertex, some running out, are
//! rounded instead each in turn by `fillet::roll` (any faces it rolls between), each piece cut off
//! a convex edge and filled in at a concave one. Edges that cannot be rounded as they stand, with a
//! face between two of them, may swallow it (`swallowed`).
use super::boolean::{combined,Op};
use super::geom::{around,Curve,Frame,Surface,Uv,V};
use super::topo::{reverse_loop,Brep,Coedge,Edge,EdgeCurve,Face,Pcurve};
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::collections::{BTreeMap,BTreeSet};
use std::f64::consts::{PI,TAU};

/// One rounded edge: its two faces (`[a, b]`) and their outward normals, the run's sense along the
/// edge, and whether it is convex.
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
}

/// How a corner the rounds reach is closed, by how many of its three edges are rounded.
enum Close {
    /// All three: the ball touching its three faces, a sphere's triangle between the rounds' arcs.
    Ball,
    /// Two, the third edge `sharp` left so: the two rounds run on past the corner to meet in the
    /// plane through it square to `m`, the plane their cylinders meet in.
    Mitre { sharp: usize,m: V },
    /// One: it runs out on the plane of the face `face` it does not lie beside, of outward normal
    /// `n`.
    End { face: usize,n: V },
    /// All three, the round `lone` (an index into the rounds) of the other convexity from the two
    /// beside the face `shared`, of outward normal `n`: the pair's ball rolls round the lone round's
    /// cylinder with its centre `r` off the shared face and `2r` from the lone axis, on the conic
    /// where the plane `r` off that face cuts the cylinder of radius `2r` about the axis — a circle
    /// where the lone round's faces stand square to the shared one, else an ellipse (a drafted
    /// boss). Its corner is the tube of radius `r` about that conic (a torus of radii `2r` and `r`
    /// about the circle), each of the pair ending square to its spine where the spine touches the
    /// conic, the lone round ending where the tube touches its cylinder — the conic moved halfway
    /// in to the axis, a section of the cylinder — and the shared face keeping the tube's foot, the
    /// conic moved `r` onto it.
    Torus { lone: usize,shared: usize,n: V },
}

/// A corner the rounds reach: where it stood; the point on each of their axes it is read from (the
/// centre of the ball touching its three faces, where two or three rounds meet; where one runs out,
/// its axis's point on the plane it runs out on); the rounds meeting there (indices into the
/// rounds); the vertex where the contact on each face beside a round there ends; and how it is
/// closed.
/// Each round's own point on its axis is the centre but at a torus's corner (`axis`), and each
/// round's touches are keyed by the round and the face (a torus's pair touch the face they share at
/// two points).
struct Corner { p: V,centre: V,here: Vec<usize>,axis: BTreeMap<usize,V>,touches: BTreeMap<(usize,usize),u32>,close: Close }

impl Corner {
    /// The plane round `k`'s run ends in here, a point of it and its normal: square to its spine
    /// through its point on its axis (the ball's centre, the point where a tube's pair's spine
    /// touches its conic), the mitre's, or the face's it runs out on; at a tube's corner the lone
    /// round's the plane its conic is carried into, moved halfway in to the lone axis (`Close::Torus`:
    /// that map takes the plane through the centre of normal `n` to the one of normal `2n − (n·d) d`,
    /// `d` along the axis — square to the axis where the faces stand square).
    fn cut(&self,k: usize,rd: &Round) -> (V,V) {
        match self.close {
            Close::Torus {lone,n,..} if k == lone => (self.centre,unit(sub(scale(n,2.),scale(rd.d,dot(n,rd.d))))),
            Close::Ball | Close::Torus {..} => (self.axis[&k],rd.d),
            Close::Mitre {m,..} => (self.p,m),
            Close::End {n,..} => (self.p,n),
        }
    }
    /// Where the rounds here touch face `f`, read by any of them (they touch it at one vertex but a
    /// torus's shared face).
    fn on(&self,f: usize) -> Option<u32> { self.touches.iter().find(|((_,g),_)| *g == f).map(|(_,&w)| w) }
}

/// Where the line through `p` along `d` meets the plane through `q` square to `m` (`d` not square
/// to `m`).
fn meet(p: V,d: V,(q,m): (V,V)) -> V { add(p,scale(d,dot(sub(q,p),m)/dot(d,m))) }

/// The edge where round `rd`'s cylinder, about the axis through `o` along its run, meets the plane
/// `(q, m)`, from the touch `ends[0]` (on its first face, at the arc's angle 0) to `ends[1]` (at
/// `turn`): a circle where the plane stands square to the axis, else an ellipse, the plane section
/// of a cylinder — its minor axis `r` along the plane square to the axis, its major `r / cos φ`
/// (`φ` the plane's lean from square), its parameter the cylinder's angle measured from where
/// its major axis stands.
fn section(out: &mut Brep,rd: &Round,o: V,plane: (V,V),ends: [u32;2],r: f64,tol: f64) -> Result<u32,String> {
    let (curve,t) = conic(rd,o,plane,r);
    for (k,&w) in ends.iter().enumerate() {
        let gap = distance(curve.point(t[k]),out.vertices[w as usize].p);
        if gap > 1e3*tol { return Err(format!("a round's end, where its cylinder meets a plane, stands {gap:e} off its contact")) }
    }
    Ok(out.edge(EdgeCurve::Curve(curve),t,ends))
}

/// The conic where the cylinder of radius `r` about round `rd`'s axis through `o` meets the plane
/// `(q, m)` (`section`), and its parameters from the cylinder's angle 0 to `turn`, its frame's `z`
/// on the side of the plane the axis runs to: a circle on the round's axes moved onto the plane,
/// `[0, turn]`, where the plane stands square to the axis, else the ellipse, its parameter the
/// cylinder's angle less the angle its major axis stands at.
fn conic(rd: &Round,o: V,(q,m): (V,V),r: f64) -> (Curve,[f64;2]) {
    let z = rd.axes.z;
    let along = dot(z,m);
    let c = add(o,scale(z,dot(sub(q,o),m)/along));
    if 1.-along.abs() <= 1e-12 { return (Curve::Circle(Frame {o:c,..rd.axes},r),[0.,rd.turn]) }
    // the circle's axes square to the axis, `y` in the plane and `xc` carried along the axis onto
    // it as the major axis
    let y = unit(cross(m,z));
    let xc = cross(y,z);
    let major = add(xc,scale(z,-dot(xc,m)/along));
    let start = around(-dot(xc,rd.axes.y).datan2(dot(xc,rd.axes.x)),0.,TAU);
    let x = unit(major);
    (Curve::Ellipse(Frame {o:c,x,y,z:cross(x,y)},r*norm(major),r),[start,start+rd.turn])
}

/// Loop `l` closed where a round runs out on its face: between a use ending at one end of one of
/// `arcs` and the next starting at its other, that arc, its pcurve `s`'s inverse.
fn closed_by(out: &Brep,l: Vec<Coedge>,arcs: &[u32],s: &Surface,name: &str) -> Result<Vec<Coedge>,String> {
    let mut closed = Vec::new();
    for (i,c) in l.iter().enumerate() {
        closed.push(c.clone());
        let (to,from) = (out.ends(c)[1],out.ends(&l[(i+1)%l.len()])[0]);
        if to == from { continue }
        let e = arcs.iter().copied().find(|&e| { let v = out.edges[e as usize].v; v == [to,from] || v == [from,to] })
            .ok_or_else(|| format!("the face `{name}` is left open where a round runs out on it"))?;
        let v = out.edges[e as usize].v;
        let at = |w: u32| s.inverse(out.vertices[w as usize].p);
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

/// A plane face's outward normal, or why it has none.
fn plane_normal(f: &Face) -> Result<V,String> {
    match f.surface {
        Surface::Plane(fr) => Ok(if f.reversed { scale(fr.z,-1.) } else { fr.z }),
        ref s => Err(format!("a round beside a face `{}` on a {}: only rounds between planes are built in one call",f.name,s.kind())),
    }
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
        let mut normals = [[0.;3];2];
        for (k,(fi,li,ci)) in [ua,ub].into_iter().enumerate() {
            normals[k] = plane_normal(&b.faces[fi])?;
            let along = if b.faces[fi].loops[li][ci].reversed { scale(d,-1.) } else { d };
            across[k] = unit(cross(normals[k],along));
        }
        let convex = dot(across[0],normals[1]) < 0.;
        if !(norm(cross(across[0],across[1])) > 1e-9) {
            return Err(format!("the faces `{}` and `{}` meet along {p0:?}–{p1:?} tangent or folded flat: no ball rounds them",
                b.faces[faces[0]].name,b.faces[faces[1]].name))
        }
        // from the spine toward each contact: along each face's outward normal at a convex edge, the
        // ball inside the material; against it at a concave one, the ball in the void
        let side = if convex { 1. } else { -1. };
        let (x,to_b) = (scale(normals[0],side),scale(normals[1],side));
        // the axis turned so the arc runs the positive way from `x` to the other contact
        let z = if dot(to_b,cross(d,x)) < 0. { scale(d,-1.) } else { d };
        let y = cross(z,x);
        let turn = dot(to_b,y).datan2(dot(to_b,x));
        rounds.push(Round {edge:e,faces,normals,d,convex,axes:Frame {o:[0.;3],x,y,z},turn});
    }
    // the new boundary: untouched vertices kept; each corner's rounds touching its faces where
    // their contacts end, on the plane each run ends in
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
        // the three faces there, each with its outward normal
        let mut faces: BTreeMap<usize,V> = BTreeMap::new();
        for &e in &at[&v] {
            for &(f,..) in &uses[e] {
                if let std::collections::btree_map::Entry::Vacant(s) = faces.entry(f) { s.insert(plane_normal(&b.faces[f])?); }
            }
        }
        let n: Vec<V> = faces.values().copied().collect();
        let [na,nb,nc] = n[..] else { return Err(format!("the corner at {p:?} lies between {} faces, not three",faces.len())) };
        if !(dot(na,cross(nb,nc)).abs() > 1e-9) { return Err(format!("the corner at {p:?} has two of its faces parallel")) }
        // the centre `r` inside each plane a round lies beside at a convex corner, outside at a
        // concave one
        let side = |k: usize| if rounds[k].convex { -1. } else { 1. };
        let sign = side(here.iter().copied().find(|&k| Some(k) != lone).expect("a round meeting another"));
        let level = |f: usize| dot(faces[&f],p)+sign*r;
        let ids: Vec<usize> = faces.keys().copied().collect();
        let (centre,close) = match (lone,&here[..]) {
            (Some(lone),_) => {
                // the lone round's faces, and the face the pair share
                let [fa,fb] = rounds[lone].faces;
                let shared = ids.iter().copied().find(|f| !rounds[lone].faces.contains(f)).expect("a corner of three faces");
                let nf = faces[&shared];
                // the conic the pair's ball runs on has semi-axes `2r` and `2r / cos ψ`, `ψ` the lone
                // axis's lean from the shared face's normal, and bends tightest `2r cos ψ` round: the
                // tube of radius `r` about it folds on itself where the lean reaches 60°
                if !(dot(rounds[lone].d,nf).abs() > 0.5+1e-9) {
                    return Err(format!("convex and concave rounds meeting at {p:?}, `{}` and `{}` leaning to `{}` by 60° or \
                        more: the pair's ball would roll round the one round on a pipe folding on itself",b.faces[fa].name,
                        b.faces[fb].name,b.faces[shared].name))
                }
                // the lone round's axis where it meets the plane of the pair's spines: `r` off the
                // shared face the pair's way, `r` off each of its own faces its own way
                let centre = super::ssi::solve3([faces[&fa],faces[&fb],nf],[level(fa)-2.*sign*r,level(fb)-2.*sign*r,level(shared)]);
                (centre,Close::Torus {lone,shared,n:nf})
            }
            (None,[_,_,_]) => (super::ssi::solve3([na,nb,nc],[level(ids[0]),level(ids[1]),level(ids[2])]),Close::Ball),
            (None,&[j,k]) => {
                // the face both lie beside, and the one beside each alone
                let shared = rounds[j].faces.into_iter().find(|f| rounds[k].faces.contains(f))
                    .ok_or_else(|| format!("the rounds meeting at {p:?} lie beside no face together"))?;
                let other = |k: usize| rounds[k].faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces");
                let (fa,fb) = (other(j),other(k));
                let (nf,na,nb) = (faces[&shared],faces[&fa],faces[&fb]);
                // where they meet the face they share at different angles, their cylinders meet in no
                // plane, nor their contacts on the corner's sharp edge at one point
                if (dot(na,nf)-dot(nb,nf)).abs() > 1e-9 {
                    return Err(format!("rounds meeting at {p:?}, beside `{}` at different angles to `{}` and `{}`, whose edge \
                        stays sharp: they meet in no mitre",b.faces[shared].name,b.faces[fa].name,b.faces[fb].name))
                }
                let sharp = at[&v].iter().copied().find(|&e| !is_round(e)).expect("a corner of three edges, two rounded");
                (super::ssi::solve3([na,nb,nf],[level(fa),level(fb),level(shared)]),Close::Mitre {sharp,m:unit(sub(na,nb))})
            }
            (None,&[k]) => {
                let rd = &rounds[k];
                let face = ids.iter().copied().find(|f| !rd.faces.contains(f)).expect("a corner of three faces");
                let ne = faces[&face];
                if dot(rd.d,ne).abs() <= 1e-9 {
                    return Err(format!("a round ending at {p:?} runs along `{}`, never out on it",b.faces[face].name))
                }
                let [fa,fb] = rd.faces;
                (super::ssi::solve3([faces[&fa],faces[&fb],ne],[level(fa),level(fb),dot(ne,p)]),Close::End {face,n:ne})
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
                let beside = rounds[k].faces.into_iter().find(|&f| f != shared).expect("a round lies beside two faces");
                let (ng,d) = (faces[&beside],rounds[lone].d);
                add(centre,scale(sub(ng,scale(d,dot(n,ng)/dot(n,d))),2.*sign*r))
            }
            _ => centre,
        })).collect();
        let mut corner = Corner {p,centre,here,axis,touches:BTreeMap::new(),close};
        // each face beside a round touched where its contact meets the plane the run ends in (where
        // two corners' balls are one — a plate rounded to half its thickness — they touch a face
        // they share at one vertex)
        for &k in &corner.here {
            let rd = &rounds[k];
            let cut = corner.cut(k,rd);
            if dot(rd.d,cut.1).abs() <= 1e-9 { return Err(format!("a round ending at {p:?} runs along the plane it ends in")) }
            for (f,nf) in rd.faces.into_iter().zip(rd.normals) {
                let q = meet(sub(corner.axis[&k],scale(nf,side(k)*r)),rd.d,cut);
                let same = touched.iter().copied().find(|&w| distance(out.vertices[w as usize].p,q) <= tol);
                let w = same.unwrap_or_else(|| { let w = out.vertex(q); touched.push(w); w });
                let shared = matches!(corner.close,Close::Torus {shared,..} if shared == f);
                if !shared && corner.on(f).is_some_and(|was| was != w) {
                    return Err(format!("the rounds meeting at {p:?} touch `{}` at two points",b.faces[f].name))
                }
                corner.touches.insert((k,f),w);
            }
        }
        if let Close::Mitre {sharp,..} = corner.close {
            let [x,y] = [0,1].map(|i| corner.on(uses[sharp][i].0));
            if x != y { return Err(format!("the rounds meeting at {p:?} touch the edge they leave sharp at two points")) }
        }
        corners.insert(v,corner);
    }
    // the edges kept, those a corner reached ending where the rounds touch them now (a mitre's
    // sharp edge, the edges a run ends between)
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
            Some(c) => uses[e].iter().find_map(|&(f,..)| c.on(f)).expect("a sharp edge beside a round"),
        });
        let (was,now) = (ed.v.map(|w| b.vertices[w as usize].p),ends.map(|w| out.vertices[w as usize].p));
        if !matches!(ed.curve,EdgeCurve::Curve(Curve::Line {..})) {
            return Err(format!("the edge from {:?} to {:?} a round ends at is no line",was[0],was[1]))
        }
        let len = distance(now[0],now[1]);
        if !(dot(sub(now[1],now[0]),sub(was[1],was[0])) > tol*distance(was[0],was[1])) {
            return Err(format!("a round of {r} is larger than the faces beside the edge from {:?} to {:?} can hold: it \
                takes the edge, which it leaves sharp, to nothing",was[0],was[1]))
        }
        out.edges.push(Edge {curve:EdgeCurve::Curve(Curve::Line {p:now[0],d:scale(sub(now[1],now[0]),1./len)}),t:[0.,len],v:ends,tol:0.});
    }
    // each round's contact lines on its two faces, each with its use's line in the face's
    // parameters, and its arcs at its two ends (each with whether it runs from the second face's
    // touch to the first's, as a mitre's does for one of the two rounds sharing it)
    let mut contact: BTreeMap<(usize,usize),(u32,Pcurve)> = BTreeMap::new();
    let mut arcs: Vec<[(u32,bool);2]> = Vec::new();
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
            arcs.push([(arc,false);2]);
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
            let frame = b.faces[f].surface.frame();
            let uv = |p: V| -> Uv { let [u,v,_] = frame.local(p); [u,v] };
            contact.insert((rd.edge,f),(e,Pcurve::Line {a:uv(pa),b:uv(pz)}));
        }
        let mut ends = [(0,false);2];
        for (end,&v) in ed.v.iter().enumerate() {
            let c = &corners[&v];
            let touches = [c.touches[&(k,rd.faces[0])],c.touches[&(k,rd.faces[1])]];
            ends[end] = match c.close {
                // where the tube touches its cylinder: a circle square to the axis, or an ellipse
                Close::Torus {lone,..} if lone == k => (section(&mut out,rd,c.centre,c.cut(k,rd),touches,r,tol)?,false),
                Close::Ball | Close::Torus {..} =>
                    (out.edge(EdgeCurve::Curve(Curve::Circle(Frame {o:c.axis[&k],..rd.axes},r)),[0.,rd.turn],touches),false),
                Close::Mitre {..} => match mitres.get(&v) {
                    Some(&e) => (e,out.edges[e as usize].v[0] != touches[0]),
                    None => { let e = section(&mut out,rd,c.centre,c.cut(k,rd),touches,r,tol)?; mitres.insert(v,e); (e,false) }
                },
                Close::End {face,..} => {
                    let e = section(&mut out,rd,c.centre,c.cut(k,rd),touches,r,tol)?;
                    runs_out.entry(face).or_default().push(e);
                    (e,false)
                }
            };
        }
        arcs.push(ends);
    }
    // each tube: its foot on the face the pair share, its conic moved `r` onto that face (a circle
    // of radius `2r` about the lone round's axis where the faces stand square) from where the pair
    // beside the lone round's first face touches it to where the other does, which that face's loop
    // takes; and its patch between the lone round's end (where the tube touches the lone round's
    // cylinder: on a torus `v = π`, on a tube about an ellipse a curve its `v` turns along, inverted),
    // the pair's end circles (lines of `u` at the conic's ends) and its foot (a line of `v`, a
    // quarter turn round the tube toward the shared face), its material on the pair's side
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
        let (spine,[u0,u1]) = conic(rd,c.centre,(c.centre,nf),2.*r);
        let (frame,foot) = match spine {
            Curve::Circle(f,big) => (f,Curve::Circle(Frame {o:sub(f.o,scale(nf,sign*r)),..f},big)),
            Curve::Ellipse(f,a,big) => (f,Curve::Ellipse(Frame {o:sub(f.o,scale(nf,sign*r)),..f},a,big)),
            _ => unreachable!("a plane section of a cylinder is a conic"),
        };
        for (u,w) in [(u0,g0),(u1,g1)] {
            let gap = distance(foot.point(u),out.vertices[w as usize].p);
            if gap > 1e3*tol { return Err(format!("a corner's foot, its conic moved onto the face it stands on, stands {gap:e} \
                off the pair's touch there")) }
        }
        let foot = out.edge(EdgeCurve::Curve(foot),[u0,u1],[g0,g1]);
        runs_out.entry(shared).or_default().push(foot);
        let surface = Surface::tube(frame,spine,r);
        let down = if -sign*dot(nf,frame.z) > 0. { PI/2. } else { 1.5*PI };
        // the lone round's touches round the tube from its spine, beside `v = π` (on it, on a torus)
        let inner = |w: u32| { let v = surface.inverse(out.vertices[w as usize].p)[1]; v+TAU*((PI-v)/TAU).round() };
        let end = |k: usize| arcs[k][usize::from(b.edges[rounds[k].edge].v[1] == v)].0;
        let uv: BTreeMap<u32,Uv> = BTreeMap::from([(t0,[u0,inner(t0)]),(t1,[u1,inner(t1)]),(g0,[u0,down]),(g1,[u1,down])]);
        let walk = |e: u32,from: u32| {
            let ed = &out.edges[e as usize];
            Coedge {edge:e,reversed:ed.v[0] != from,pcurve:Pcurve::Inverse {a:uv[&ed.v[0]],b:uv[&ed.v[1]]}}
        };
        let mut l = vec![walk(end(lone),t0),walk(end(pairs[1]),t1),walk(foot,g1),walk(end(pairs[0]),g0)];
        let at = [uv[&t0],uv[&t1],uv[&g1],uv[&g0]];
        let area: f64 = (0..4).map(|i| { let (p,q) = (at[i],at[(i+1)%4]); p[0]*q[1]-p[1]*q[0] }).sum();
        let reversed = !convex;
        if (area > 0.) == reversed { l = reverse_loop(l); }
        tori.push(Face {surface,reversed,loops:vec![l],name:"corner".into()});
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
                    Coedge {edge:e,reversed:c.reversed,pcurve:Pcurve::Line {a:uv(a),b:uv(z)}}
                }
                None => Coedge {edge:kept_edge[&(c.edge as usize)],..c.clone()},
            }).collect()).collect();
        if let Some(ends) = runs_out.get(&fi) {
            loops = loops.into_iter().map(|l| closed_by(&out,l,ends,&f.surface,&f.name)).collect::<Result<_,_>>()?;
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
    // each round's cylinder: arc, far contact, arc back, near contact back — counter-clockwise in
    // its parameters where the run's sense and the arc's agree, its material inside at a convex
    // edge. An arc on a sphere or square to the spine is a line of its parameters; a mitre's or a
    // run's end on a plane aslant is its ellipse inverted, from the touch on the first face (`u =
    // 0`) to the other's (`u = turn`)
    for (k,rd) in rounds.iter().enumerate() {
        if gone.contains(&rd.edge) { continue }
        let ed = &b.edges[rd.edge];
        // from the first corner's point on the axis
        let frame = Frame {o:corners[&ed.v[0]].axis[&k],..rd.axes};
        let (la,lb) = (contact[&(rd.edge,rd.faces[0])].0,contact[&(rd.edge,rd.faces[1])].0);
        let v_of = |w: u32| dot(sub(out.vertices[w as usize].p,frame.o),frame.z);
        let [va,vb] = [la,lb].map(|e| out.edges[e as usize].v.map(v_of));
        let arc = |end: usize| -> Pcurve {
            let (e,back) = arcs[k][end];
            let (a,z) = ([0.,va[end]],[rd.turn,vb[end]]);
            match out.edges[e as usize].curve {
                EdgeCurve::Curve(Curve::Circle(..)) => Pcurve::Line {a,b:z},
                _ if back => Pcurve::Inverse {a:z,b:a},
                _ => Pcurve::Inverse {a,b:z},
            }
        };
        let mut l = vec![
            Coedge {edge:arcs[k][0].0,reversed:arcs[k][0].1,pcurve:arc(0)},
            Coedge {edge:lb,reversed:false,pcurve:Pcurve::Line {a:[rd.turn,vb[0]],b:[rd.turn,vb[1]]}},
            Coedge {edge:arcs[k][1].0,reversed:!arcs[k][1].1,pcurve:arc(1)},
            Coedge {edge:la,reversed:true,pcurve:Pcurve::Line {a:[0.,va[0]],b:[0.,va[1]]}},
        ];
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
        let arc_of = |k: usize| { let end = usize::from(b.edges[rounds[k].edge].v[1] == v); arcs[k][end].0 };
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
