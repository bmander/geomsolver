//! **Offsets** (contract/offsets.md): a solid grown or shrunk by a distance, a solid
//! hollowed to a wall, a sheet thickened — each the union of the pieces its points are nearest.
//!
//! A point outside a solid within `d` of it has a nearest point on the boundary, inside a face, on
//! an edge or at a vertex, and stands off it along the face's outward normal, in the wedge of the
//! normals of an edge's two faces, or in the cone of a vertex's.  So the solid grown by `d` is the
//! solid with, for each face, its **normal sweep** (`normal_sweep`: every `q + s n(q)`, `q` in the
//! face, `s` over `[0, d]`), for each convex edge the **tube** of radius `d` about it, and for each
//! corner the **ball** of radius `d` about it: every piece lies within `d` of the solid, and every
//! point within `d` lies in a piece.  Shrunk is the dual: the solid less the inward sweeps, the
//! tubes about its concave edges and the balls at its concave corners.  Nothing is classified by
//! shape, and where the grown faces meet one another — a groove grown shut, a torus grown past its
//! hole — the union decides, as the definition does.
//!
//! **Sharp joins** (`Join::Sharp`) are the other set an offset is asked for: each face moved along
//! its normal and the moved faces extended until they meet.  Two planes meeting along a line are
//! joined by the prism of the kite between the edge, its two moved copies and the line the moved
//! planes meet in; a corner of three planes by the parallelepiped the moved planes and the faces'
//! own bound.  Sharp joins of curved faces are refused, naming the edge.
//!
//! Every piece is built exactly by the kernel's own sweeps (`build::prism`, `build::revolve`,
//! `build::sphere`), and combined by its Booleans.  A face no profile's prism or band of
//! revolution takes — a plane's loop of ellipses, a cylinder's face an ellipse bounds, a cone's or a
//! torus's a plane cuts aslant — is carried between its moved copies wherever its surface moved
//! along its normal keeps its parameters (`carried_sweep`, `Surface::normal_moved`): the face moved
//! is the face on that surface with its own pcurves, its edges carried along the normal
//! (`parallel::Parallel`) — or, where the move is an affine map of space (a plane's, a cylinder's, a
//! sphere's), its image — so a spline sheet's face, whose offset has no closed form, is carried on
//! its exact offset (`Surface::Offset`) as a torus's is on the torus of its tube grown, and an
//! affine image's (an ellipsoid's) on its exact net's (`on_nets`); a crease
//! along a curve no closed form carries a tube along is the ball carried along it (`swept_tube`).
//! A face whose normal sweep has no exact construction here yet — a surface whose offset over its own
//! parameters is not read (a blend, a family's wall, an image with no exact net, a curve swept or
//! turned that is no spline and no ellipse) — is refused, naming it and a point on it.
use crate::{About,KernelError,Witness};
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::boolean::{combined,combined_known,Known,Op};
use super::build::{kept,named,prism,revolve,sphere,square,disc,Profile,ProfileEdge};
use super::affine::Affine;
use super::geom::{around,flat,tolerance,Carry,Curve,Frame,Rigid,Surface,Uv,V};
use super::blend::Blend;
use super::topo::{nearest_within,reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Face,FaceId,FaceOrigin,FaceSource,Pcurve,VertexId};
use std::sync::Arc;
use super::build::family::{family_solid,Spine};
use super::canal;
use super::plane_parallel::PlaneParallel;
use super::fit::{on_nets,samples,sensed};
use super::trajectory::{Motion,Path,Trajectory};
use crate::util::space::{add,cross,distance,dot,lerp,norm,scale,sub,unit};
use std::collections::{BTreeMap,BTreeSet};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

/// How the moved faces of an offset are joined where they part: by the round of the distance set
/// (a tube about an edge, a ball about a corner), or by extending them until they meet.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Join { Round,Sharp }

/// Which way an offset moves the faces: along their outward normals or against them.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Side { Out,In }

impl Side {
    fn sign(self) -> f64 { match self { Side::Out => 1.,Side::In => -1. } }
}

/// A piece of an offset, and what it is called where a Boolean refuses it.
type Piece = (String,Brep);

/// What a piece of an offset is made from: a face's sweep, the join along an edge (its index), or
/// the corner at a vertex (its index).
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
enum By { Face(usize),Edge(EdgeId),Corner(VertexId) }

/// The solid `b` grown by `d` (> 0): every point within `d` of it (`Join::Round`), or with its
/// faces moved out by `d` and extended until they meet (`Join::Sharp`).
pub fn grown(b: &Brep,d: f64,join: Join) -> Result<Brep,KernelError> {
    positive(d,"a growth")?;
    let b: &Brep = &on_spheres(b);
    let all = vec![true;b.faces().len()];
    // **the tubes about curved creases united first**: a curved crease's tube holds the
    // whole of its edge's neighbourhood, so a sweep's end that stops all but at the edge — a bore's
    // floor grown to a hair under the top, its plane a micrometre below where the bore's wall meets
    // its rim's torus — ends inside the tube, clear of every face, where united first with the
    // wall's sweep it left a strip of cylinder lying within the tolerance of the torus all across,
    // which no Boolean can tell in or out.  The straight creases' tubes and the corners' balls
    // stay after the sweeps, as before: a thin slab's cylinders, united with each other first,
    // meet along seams a hair apart that the sweeps alone would have covered
    let mut made = owned_pieces(b,&all,Side::Out,d,join)?;
    let line = |e: EdgeId| matches!(b[e].curve,EdgeCurve::Curve(Curve::Line {..}));
    made.sort_by_key(|m| match m.0 {
        By::Edge(e) if !line(e) => 0,
        By::Face(_) => 1,
        By::Edge(_) => 2,
        By::Corner(_) => 3,
    });
    if join == Join::Round {
        let tubed: BTreeSet<EdgeId> = made.iter().filter_map(|m| match m.0 { By::Edge(e) => Some(e),_ => None }).collect();
        let reach = (2.*d*CLOSED*tolerance(b.size())).sqrt();
        made.retain(|m| !matches!(m.0,By::Face(f) if in_a_tube(b,f,&tubed,reach)));
    }
    folded(b.clone(),made.into_iter().map(|(_,p)| p).collect(),Op::Union)
}

/// **A face's sweep that lies in a tube is left out**: where every point of a face lies
/// within `ρ` of one of its own edges that is tubed, and the step from the point to the edge is
/// square to the face's normal, the face's sweep lies within `√(d² + ρ²) − d < ρ² / 2d` of the
/// tube: no farther out than `CLOSED` tolerances when `ρ² ≤ 2d · CLOSED · tol`.  So it adds
/// nothing the tube does not, and nothing a Boolean could tell from it: united with the tube it
/// left a strip of its moved face lying within the tolerance of the tube all across (a bore a
/// quarter of a micrometre deep grown by two millimetres: its wall's sweep, a band of the
/// cylinder `r − d`, beside its rim's torus).  Read for a plane and a straight edge (the distance
/// to a segment is convex, so the face's greatest is on its boundary) and for a cylinder and a
/// whole circle on it (the distance along the axis, linear over the face's domain); any other
/// face is kept.
fn in_a_tube(b: &Brep,fi: usize,tubed: &BTreeSet<EdgeId>,reach: f64) -> bool {
    let f = &b.faces()[fi];
    let own = || f.loops.iter().flatten().map(|c| c.edge);
    let read = |e: EdgeId| tubed.contains(&e) && match (&f.surface,&b[e].curve) {
        (Surface::Plane(_),EdgeCurve::Curve(Curve::Line {..})) => true,
        (Surface::Cylinder(..),EdgeCurve::Curve(Curve::Circle(..))) => (b[e].t[1]-b[e].t[0]-TAU).abs() < 1e-9,
        _ => false,
    };
    if !own().any(read) { return false }
    let mut samples = Vec::new();
    for e in own() {
        let EdgeCurve::Curve(c) = &b[e].curve else { return false };
        let t = b[e].t;
        samples.extend((0..=16).map(|k| c.point(t[0]+(t[1]-t[0])*k as f64/16.)));
    }
    own().filter(|&e| read(e)).any(|e| samples.iter().all(|&q| nearest_within(&b[e].curve,b[e].t,b[b[e].v[0]].p,q,reach).is_some()))
}

/// The solid `b` shrunk by `d` (> 0): every point of it at least `d` inside it (`Join::Round`),
/// or with its faces moved in by `d` and extended until they meet (`Join::Sharp`).
pub fn shrunk(b: &Brep,d: f64,join: Join) -> Result<Brep,KernelError> {
    positive(d,"a shrinking")?;
    let b: &Brep = &on_spheres(b);
    let all = vec![true;b.faces().len()];
    let out = folded(b.clone(),pieces(b,&all,Side::In,d,join)?,Op::Cut)?;
    if out.faces().is_empty() { return Err(KernelError::failed(format!("the solid shrunk by {d} is nothing: no point of it is that far inside"))) }
    Ok(out)
}

/// The solid `b` hollowed to a wall `t` (> 0) thick within it (`Side::In`) or outside it
/// (`Side::Out`), open at the faces `open`: the wall every point of the solid (or outside it)
/// within `t` of its other faces, joined as `join` says.  A face left open is no part of the wall,
/// so the cavity runs out through it (inside), or the wall ends where it is (outside).
pub fn shelled(b: &Brep,open: &[usize],t: f64,side: Side,join: Join) -> Result<Brep,KernelError> {
    let (b,walled) = walled(b,open,t)?;
    let b: &Brep = &b;
    let pieces = match side {
        Side::In => pieces(b,&walled,side,t,join)?,
        // outside, the wall ends where each opening is: the pieces that reach it cut off at its
        // plane, and no other (a wall beyond the plane elsewhere is the solid's own)
        Side::Out => {
            let openings = open.iter().map(|&o| Opening::of(b,o)).collect::<Result<Vec<_>,_>>()?;
            ended(b,&openings,owned_pieces(b,&walled,side,t,join)?,join)?
        }
    };
    let wall = united(pieces,"a shell with no wall")?;
    match side {
        Side::In => combined(b,&wall,Op::Common,0.).map_err(|e| e.saying(|e| format!("the wall kept within the solid: {e}"))),
        Side::Out => combined(&wall,b,Op::Cut,0.).map_err(|e| e.saying(|e| format!("the solid cut from its wall: {e}"))),
    }
}

/// **The hollow a wall `t` (> 0) thick within `b` leaves**, open at the faces `open`: every point
/// of the solid at least `t` from each of its other faces, the solid less the wall `shelled` keeps
/// (`Side::In`), so `b` less the hollow is that shell.  With no face open, `b` shrunk by `t`, each
/// of its faces' sweeps and joins cut from it in turn (`shrunk`); with one open, it runs out to the
/// open faces and lies on them, `b`'s own there.  Each face of it a face's wall moves to is called
/// what that face is, and each a join makes (a tube within a concave edge, a ball within a concave
/// corner) nothing.  A wall at least as thick as the solid is deep leaves nothing: a B-rep with
/// no faces.
pub fn hollow(b: &Brep,open: &[usize],t: f64,join: Join) -> Result<Brep,KernelError> {
    let (b,walled) = walled(b,open,t)?;
    let b: &Brep = &b;
    let pieces = pieces(b,&walled,Side::In,t,join)?;
    // (a wall thick enough to fill the solid leaves no hollow: a solid with no faces, not a refusal)
    // (slabs run on past the solid are each cut from it in turn, open or not: united with each other
    // first, every meeting of their walls out past the solid would be found, to be cut away)
    let sheets = b.faces().iter().any(|f| matches!(f.surface,Surface::BSpline(..)));
    if open.is_empty() || sheets { return folded(b.clone(),pieces,Op::Cut) }
    let wall = united(pieces,"a shell with no wall")?;
    combined(b,&wall,Op::Cut,0.).map_err(|e| e.saying(|e| format!("the wall cut from the solid: {e}")))
}

/// A shell's solid as its offsets read it (`on_spheres`) and which of its faces are walled — all
/// but `open` — for a wall `t` thick: refused for a thickness of nothing or less, a face open that
/// is none of the solid's, or every face open.
fn walled<'a>(b: &'a Brep,open: &[usize],t: f64) -> Result<(std::borrow::Cow<'a,Brep>,Vec<bool>),KernelError> {
    positive(t,"a wall")?;
    if let Some(&f) = open.iter().find(|&&f| f >= b.faces().len()) { return Err(KernelError::failed(format!("no face {f} to leave open"))) }
    let walled: Vec<bool> = (0..b.faces().len()).map(|f| !open.contains(&f)).collect();
    if !walled.contains(&true) { return Err(KernelError::failed("a shell open at every face has no wall")) }
    Ok((on_spheres(b),walled))
}

/// A face left open on a wall outside a solid: its plane, by a point of it and its outward normal,
/// and the edges and vertices it is bounded by.
struct Opening { face: usize,o: V,n: V,edges: BTreeSet<EdgeId>,vertices: BTreeSet<VertexId> }

impl Opening {
    fn of(b: &Brep,o: usize) -> Result<Opening,KernelError> {
        let f = &b.faces()[o];
        let Surface::Plane(fr) = f.surface else {
            return Err(KernelError::failed(format!("{} is left open on a wall outside the solid: only a plane cuts one off yet",face_name(b,o))))
        };
        let edges: BTreeSet<EdgeId> = f.loops.iter().flatten().map(|c| c.edge).collect();
        let vertices = edges.iter().flat_map(|&e| b[e].v).collect();
        Ok(Opening {face:o,o:fr.o,n:if f.reversed { scale(fr.z,-1.) } else { fr.z },edges,vertices})
    }
    /// How far `p` stands beyond the opening's plane (outward positive).
    fn beyond(&self,p: V) -> f64 { dot(sub(p,self.o),self.n) }
    /// Which side of the plane the points `ps` lie: `Some(-1)` or `Some(1)` all on one side, `Some(0)`
    /// all on it (within `tol`), `None` on both.
    fn side(&self,ps: &[V],tol: f64) -> Option<i8> {
        let (lo,hi) = ps.iter().map(|&p| self.beyond(p)).fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),x| (l.min(x),h.max(x)));
        match (lo >= -tol,hi <= tol) { (true,true) => Some(0),(false,true) => Some(-1),(true,false) => Some(1),(false,false) => None }
    }
}

/// **Where a piece of an outward shell is ended at an opening** (`by` names what it is made from;
/// `joined`, the edges and corners joins were built at): kept on one side of the opening's plane
/// (`Some((side, must))`, `side` along its outward normal, `must` where the piece reaches past the
/// plane; a cut not a must changes no point of the piece, and is made only beside one that is, to
/// leave the plane one face where it ends them), or left whole (`None`).  A wall lies wholly on
/// one side of the plane, or meets it square, or it is refused, never cut where it should not be:
/// - a join along an opening's edge, or at a corner of it, is a round's (a sharp shell builds none
///   there): kept on the solid's side of its plane, the side its walls stand on, the crease convex;
/// - a face meeting an opening (along an edge or at a corner), or a join along an edge ending at a
///   corner of it, that meets it square ends in its plane: one lying across the plane is left whole
///   (so a face reaching past the plane elsewhere, the floor of an L open at its step, keeps all of
///   itself), as is one lying in it, its wall the opening's neighbour's;
/// - one meeting it aslant is kept on the side it stands on, cut where moved it runs past the
///   plane; where it falls short of the plane the opening's tube or corner ball, a round's, fills
///   the gap, and a sharp shell, whose moved walls would have to be carried on to the plane, and a
///   gap no such join fills, are refused, as is a wall aslant across the plane.
fn ending(b: &Brep,o: &Opening,joined: &BTreeSet<By>,by: By,join: Join,tol: f64) -> Result<Option<(i8,bool)>,KernelError> {
    // what meets the opening: its points, whether it meets the plane square, and, aslant, whether
    // moved it runs past the plane, falls short of it, and what falls short is filled
    let (what,points,square,rates,filled): (&str,Vec<V>,bool,Vec<f64>,bool) = match by {
        By::Corner(v) => return Ok(o.vertices.contains(&v).then_some((-1,true))),
        By::Edge(e) if o.edges.contains(&e) => return Ok(Some((-1,true))),
        By::Edge(e) => {
            let edge = &b[e];
            let EdgeCurve::Curve(c) = &edge.curve else { return Ok(None) };
            let ends: Vec<usize> = (0..2).filter(|&k| o.vertices.contains(&edge.v[k])).collect();
            if ends.is_empty() { return Ok(None) }
            let points = (0..=8).map(|k| edge.point(edge.t[0]+(edge.t[1]-edge.t[0])*k as f64/8.,b.vertices())).collect();
            let square = ends.iter().all(|&k| dot(unit(c.tangent(edge.t[k])),o.n).abs() >= 1.-1e-9);
            // aslant, the tube's flat end runs past the plane on one side and falls short of it on
            // the other, where the corner's ball fills it
            ("its edge",points,square,vec![-1.,1.],ends.iter().all(|&k| joined.contains(&By::Corner(edge.v[k]))))
        }
        By::Face(fi) => {
            let f = &b.faces()[fi];
            let (runs,_) = samples(b,f);
            let shared: Vec<EdgeId> = runs.iter().map(|r| r.0).filter(|e| o.edges.contains(e)).collect();
            let corners: BTreeSet<VertexId> = runs.iter().flat_map(|r| b[r.0].v).filter(|v| o.vertices.contains(v)).collect();
            if corners.is_empty() { return Ok(None) }
            let mut contact: Vec<V> = runs.iter().filter(|r| shared.contains(&r.0)).flat_map(|r| r.1.iter().map(|&uv| f.surface.point(uv))).collect();
            contact.extend(corners.iter().map(|&v| b[v].p));
            let points = runs.iter().flat_map(|(_,run)| run.iter().map(|&uv| f.surface.point(uv))).collect();
            // how fast each point of contact runs past the plane as the face moves out
            let rates = contact.iter().map(|&p| outward(b,fi,p).map(|n| dot(n,o.n))).collect::<Result<Vec<f64>,KernelError>>()?;
            let square = rates.iter().all(|m| m.abs() <= 1e-9);
            // short of the plane: filled where the opening's own tube and corner balls are
            let filled = shared.iter().all(|&e| joined.contains(&By::Edge(e))) && corners.iter().all(|&v| joined.contains(&By::Corner(v)));
            ("its face",points,square,rates,filled)
        }
    };
    match o.side(&points,tol) {
        Some(0) => Ok(None),
        None if square => Ok(None),
        None => Err(KernelError::failed(format!("{what} runs across the plane of {}, left open, aslant",face_name(b,o.face)))),
        Some(s) if square => Ok(Some((s,false))),
        Some(s) => {
            // a rate along the side `s` falls short of the plane, against it runs past
            let k = s as f64;
            if join == Join::Sharp || rates.iter().any(|&m| k*m > 1e-9) && !filled {
                return Err(KernelError::failed(format!("{what} meets {}, left open, aslant: {}",face_name(b,o.face),match join {
                    Join::Sharp => "a sharp wall carried on to an opening's plane is built only where it meets it square, yet",
                    Join::Round => "what its moved wall leaves short of the plane no round of the opening fills",
                })))
            }
            Ok(Some((s,rates.iter().any(|&m| k*m < -1e-9))))
        }
    }
}

/// **An outward shell's pieces ended at its openings** (`ending`): the pieces ended alike united
/// first and cut once, so each opening's plane holds one face where it ends them all (a box's rim
/// one ring, not a face for each piece that reaches it), and a piece no opening ends left whole.
fn ended(b: &Brep,openings: &[Opening],made: Vec<(By,Piece)>,join: Join) -> Result<Vec<Piece>,KernelError> {
    let tol = tolerance(b.size());
    let joined: BTreeSet<By> = made.iter().map(|m| m.0).filter(|by| !matches!(by,By::Face(_))).collect();
    // the pieces by the cuts that end them, (opening, side) each, and the cuts any of them must take
    let mut groups: BTreeMap<Vec<(usize,i8)>,(Vec<Piece>,BTreeSet<(usize,i8)>)> = BTreeMap::new();
    for (by,(what,p)) in made {
        let (mut cuts,mut musts) = (Vec::new(),Vec::new());
        for (k,o) in openings.iter().enumerate() {
            if let Some((s,must)) = ending(b,o,&joined,by,join,tol).map_err(|e| e.saying(|e| format!("{what}: {e}")))? {
                cuts.push((k,s));
                if must { musts.push((k,s)); }
            }
        }
        let g = groups.entry(cuts).or_default();
        g.0.push((what,p));
        g.1.extend(musts);
    }
    let mut out = Vec::new();
    for (pieces,musts) in groups.into_values() {
        let what = match &pieces[..] { [(w,_)] => w.clone(),_ => format!("{} pieces ended alike",pieces.len()) };
        let mut group = united(pieces,"no piece")?;
        for (k,s) in musts {
            let o = &openings[k];
            group = kept(&group,o.o,scale(o.n,s as f64),0.).map_err(|e| e.saying(|e| format!("{what} cut off at the plane of {}: {e}",face_name(b,o.face))))?;
            if group.faces().is_empty() { break }
        }
        if !group.faces().is_empty() { out.push((what,group)); }
    }
    Ok(out)
}

/// A sheet `sheet` (faces bounding no solid, each oriented, neighbours turning one way) thickened
/// over `s` along its faces' normals: every `q + s n(q)`, `s` from `s[0]` to `s[1]` (`s[0] < s[1]`,
/// either side of the sheet), its creases joined as `join` says on the side where its moved faces
/// part, and its rims the walls its boundary sweeps.
pub fn thickened(sheet: &Brep,s: [f64;2],join: Join) -> Result<Brep,KernelError> {
    if !(s[0] < s[1] && s.iter().all(|x| x.is_finite())) { return Err(KernelError::failed(format!("a sheet thickened over {s:?}, no depth"))) }
    let sheet: &Brep = &on_spheres(sheet);
    let all = vec![true;sheet.faces().len()];
    let uses = uses(sheet);
    let mut pieces = (0..sheet.faces().len()).map(|fi| own_sweep(sheet,fi,s).map(|p| (face_name(sheet,fi),p)))
        .collect::<Result<Vec<Piece>,KernelError>>()?;
    for (side,depth) in [(Side::Out,s[1]),(Side::In,-s[0])] {
        if depth > 0. { pieces.extend(joins(sheet,&uses,&all,side,depth,join,Of::Sheet,&BTreeSet::new())?.into_iter().map(|(_,p)| p)); }
    }
    // (one piece alone meets no Boolean, which checks what it returns)
    let alone = pieces.len() == 1;
    let out = united(pieces,"a sheet with no face")?;
    if alone { sound(out) } else { Ok(out) }
}

/// **A sweep returned as it was built, with no Boolean after it, is held to `Brep::check`** as a
/// Boolean's result is (`Tol::checked`), and refused where it fails: an ellipsoid's face cut
/// aslant was thickened to a solid whose edge stood six units off its corner, and returned (#1030).
fn sound(b: Brep) -> Result<Brep,KernelError> {
    b.check(super::tolerant::Tol::new(tolerance(b.size())).checked()).map_err(|e| e.during("check"))?;
    Ok(b)
}

/// **`b` with each spline face that lies on a sphere put on it** (`sphere_of`, `recharted`): the
/// same set, each such face's edges its own, its pcurves read again on the sphere — so its sweep
/// is a sphere's, exactly, as a ball's is however it was drawn.  A spline face on no sphere, or
/// one the sphere's chart does not hold whole, is left as it is (and refused by its sweep, naming
/// it).  Each affine image's face is put on its exact net first (`on_nets`).
fn on_spheres(b: &Brep) -> std::borrow::Cow<'_,Brep> {
    let out = on_nets(b);
    let mut ed: Option<crate::topo::Editor> = None;
    for fi in 0..out.faces().len() {
        let cur = ed.as_ref().map_or(&*out,|e| e.as_brep());
        let Surface::BSpline(_,net) = &cur.faces()[fi].surface else { continue };
        let Some(sphere) = sphere_of(net,cur,fi) else { continue };
        if let Some(face) = recharted(cur,fi,sphere) {
            ed.get_or_insert_with(|| out.clone().into_owned().edit()).set_face(FaceId::new(fi),face);
        }
    }
    match ed { Some(e) => std::borrow::Cow::Owned(e.finish()),None => out }
}

/// **The sphere a spline sheet lies on, exactly**: on each span of its net the sphere's equation
/// `|P − c w|² − r² w²` (`P / w` the rational sheet) is a polynomial of degree `2 du` in `u` and
/// `2 dv` in `v`, so where it vanishes on a grid of `(2 du + 1) × (2 dv + 1)` points of every span
/// it vanishes on the whole sheet.  The sphere is the least-squares one through those points, held
/// to them within a part in 10¹⁰ of its radius.  Where face `fi` of `b` has a corner its chart
/// collapses to a point (a pole of the net), the sphere's axis runs through it, so its pole stands
/// there too.  `None` for a sheet on no sphere.
fn sphere_of(net: &crate::nurbs::Net,b: &Brep,fi: usize) -> Option<Surface> {
    use crate::util::linalg::{min_norm_solve,Mat};
    // a polynomial sheet lies on no sphere (no polynomial charts a piece of one)
    let w = net.weights.as_ref()?;
    if w.iter().flatten().all(|&x| x == w[0][0]) { return None }
    let [du,dv] = net.domain();
    let spans = |k: usize,[a,z]: [f64;2]| -> Vec<[f64;2]> {
        let cuts: Vec<f64> = std::iter::once(a).chain(net.breaks(k,[a,z])).chain([z]).collect();
        cuts.windows(2).map(|w| [w[0],w[1]]).collect()
    };
    let mut pts = Vec::new();
    for [u0,u1] in spans(0,du) {
        for [v0,v1] in spans(1,dv) {
            for i in 0..=2*net.du { for j in 0..=2*net.dv {
                let (a,c) = ((i as f64+0.5)/(2*net.du+1) as f64,(j as f64+0.5)/(2*net.dv+1) as f64);
                pts.push(net.point(u0+a*(u1-u0),v0+c*(v1-v0)));
            } }
        }
    }
    // |p|² = 2 c·p + k, linear in (c, k), solved by least squares on its own rows
    let rows = Mat::from_vec(pts.len(),4,pts.iter().flat_map(|p| [2.*p[0],2.*p[1],2.*p[2],1.]).collect());
    let (x,rank) = min_norm_solve(&rows,&pts.iter().map(|&p| dot(p,p)).collect::<Vec<_>>(),1e-12);
    if rank < 4 { return None }
    let c = [x[0],x[1],x[2]];
    let r2 = x[3]+dot(c,c);
    if !(r2 > 0.) { return None }
    let r = r2.sqrt();
    if pts.iter().any(|&p| (distance(p,c)-r).abs() > 1e-10*r) { return None }
    // its axis through a collapsed corner of the face, where it has one
    let pole = b.faces()[fi].loops.iter().flatten().map(|co| &b.edges()[co.edge.index()])
        .find(|e| matches!(e.curve,EdgeCurve::Degenerate)).map(|e| b.vertices()[e.v[0].index()].p);
    Some(Surface::Sphere(Frame::about(c,pole.map_or([0.,0.,1.],|p| sub(p,c))),r))
}

/// **Face `fi` of `b` put on `surface`**, a surface its points lie on (`sphere_of`): each use's
/// pcurve its edge inverted onto it (`Pcurve::Inverse`), its ends' parameters walked along the
/// loop so a periodic one unwraps, a pole's taken from the use it leads on to or comes from, and a
/// collapsed edge the line between its neighbours' ends; its sense its outward normal's.  `None`
/// where a pole edge stands off the surface's poles, a loop does not close in its parameters, or
/// the face's area on it is not its area on its own surface.
fn recharted(b: &Brep,fi: usize,surface: Surface) -> Option<Face> {
    let old = &b.faces()[fi];
    let tol = tolerance(b.size());
    let periods = surface.periods();
    let pole = |uv: Uv| crate::topo::near_pole(&surface,uv,tol).is_some();
    let mut face = old.clone();
    for (li,l) in old.loops.iter().enumerate() {
        // each use's parameters at its walk's start and end, a collapsed one's to be filled in
        let mut ends: Vec<Option<(Uv,Uv)>> = Vec::with_capacity(l.len());
        let mut at: Option<Uv> = None;
        for c in l {
            let e = &b.edges()[c.edge.index()];
            if matches!(e.curve,EdgeCurve::Degenerate) { ends.push(None); continue }
            let n = 32;
            let t = |k: usize| { let f = k as f64/n as f64; if c.reversed { e.t[1]-(e.t[1]-e.t[0])*f } else { e.t[0]+(e.t[1]-e.t[0])*f } };
            let mut run: Vec<Uv> = (0..=n).map(|k| surface.inverse(e.point(t(k),b.vertices()))).collect();
            // a pole's collapsed parameter from the next point along the use
            run[0] = crate::topo::on_pole(&surface,run[0],run[1],tol);
            run[n] = crate::topo::on_pole(&surface,run[n],run[n-1],tol);
            // walked on from the last use's end, unless one of them stands at a pole
            if let Some(prev) = at { if !pole(run[0]) && !pole(prev) { run[0] = crate::topo::unwrap(run[0],prev,periods); } }
            for k in 1..=n { run[k] = crate::topo::unwrap(run[k],run[k-1],periods); }
            at = Some(run[n]);
            ends.push(Some((run[0],run[n])));
        }
        let m = l.len();
        for (k,c) in face.loops[li].iter_mut().enumerate() {
            let (a,z) = match ends[k] {
                Some(ends) => ends,
                None => {
                    // a collapsed edge: from the last use's end to the next's start, both at the pole
                    let (Some((_,from)),Some((to,_))) = (ends[(k+m-1)%m],ends[(k+1)%m]) else { return None };
                    if !pole(from) || !pole(to) { return None }
                    let to = [to[0],from[1]];
                    c.pcurve = if c.reversed { Pcurve::Line {a:to,b:from} } else { Pcurve::Line {a:from,b:to} };
                    continue
                }
            };
            c.pcurve = if c.reversed { Pcurve::Inverse {a:z,b:a} } else { Pcurve::Inverse {a,b:z} };
        }
    }
    face.surface = surface.clone();
    sensed(b,b,old,face,|uv| surface.inverse(old.surface.point(uv)))
}

/// Refused unless `d` is a positive length.
fn positive(d: f64,what: &str) -> Result<(),KernelError> {
    if d > 0. && d.is_finite() { Ok(()) } else { Err(KernelError::failed(format!("{what} by {d}: the distance must be positive"))) }
}

/// The pieces united, or refused as `none` where there are none.
fn united(pieces: Vec<Piece>,none: &str) -> Result<Brep,KernelError> {
    let mut pieces = pieces.into_iter();
    let (_,first) = pieces.next().ok_or_else(|| KernelError::failed(none))?;
    folded(first,pieces.collect(),Op::Union)
}

/// `start` combined with each piece in turn by `op`, what each step knows of its faces handed to
/// the next (#589), so a face far from every piece is boxed and checked once.
fn folded(start: Brep,pieces: Vec<Piece>,op: Op) -> Result<Brep,KernelError> {
    let (mut out,mut known): (Brep,Option<Known>) = (start,None);
    for (what,p) in pieces {
        let (o,k) = combined_known(&out,known.as_ref(),&p,op,0.).map_err(|e| e.saying(|e| format!("{what} {}: {e}",match op {
            Op::Union => "united",Op::Cut => "cut",Op::Common => "kept in common" })))?;
        (out,known) = (o,Some(k));
    }
    Ok(out)
}

/// A face's name for a refusal: its own, or its index and surface.
fn face_name(b: &Brep,fi: usize) -> String {
    let f = &b.faces()[fi];
    if f.name.is_empty() { format!("face {fi} ({})",f.surface.kind()) } else { format!("`{}` ({})",f.name,f.surface.kind()) }
}

/// The pieces of the faces `faces` marks of `b` moved `d` to `side`: each face's normal sweep, and
/// the joins where they part.
fn pieces(b: &Brep,faces: &[bool],side: Side,d: f64,join: Join) -> Result<Vec<Piece>,KernelError> {
    Ok(owned_pieces(b,faces,side,d,join)?.into_iter().map(|(_,p)| p).collect())
}

/// **An offset all but as deep as a round is as deep as it**: the distance `d`, or, where a round
/// that turns to `side` — a cylinder's, a sphere's or a torus's face that `faces` marks, running on
/// smoothly into a face beside it — has a radius within `CLOSED` tolerances of `d`, that radius. The
/// faces beside the round, moved `d`, would stop that far short of its axis or past it, a step
/// narrower than the Booleans tell apart, where the round's own piece stops at the axis.
fn at_a_round(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],side: Side,d: f64) -> f64 {
    let near = CLOSED*tolerance(b.size());
    let radius: Vec<Option<f64>> = b.faces().iter().zip(faces).map(|(f,&moved)| match f.surface {
        Surface::Cylinder(_,r) | Surface::Sphere(_,r) | Surface::Torus(_,_,r)
            if moved && (r-d).abs() <= near && f.reversed == (side == Side::Out) => Some(r),
        _ => None,
    }).collect();
    let round = |(e,u): (usize,&Vec<(usize,bool)>)| {
        let [(f,_),(g,_)] = u[..] else { return None };
        let r = radius[f].or(radius[g])?;
        (f != g && smooth_across(b,e,f,g)).then_some(r)
    };
    uses.iter().enumerate().filter_map(round).min_by(|x,y| (x-d).abs().total_cmp(&(y-d).abs())).unwrap_or(d)
}

/// `pieces`, each with what it is made from.
fn owned_pieces(b: &Brep,faces: &[bool],side: Side,d: f64,join: Join) -> Result<Vec<(By,Piece)>,KernelError> {
    let uses = uses(b);
    let d = at_a_round(b,&uses,faces,side,d);
    let s = match side { Side::Out => [0.,d],Side::In => [-d,0.] };
    let mut out = Vec::new();
    let slabs = match side { Side::In => slabs(b,&uses,faces,d)?,Side::Out => BTreeMap::new() };
    let tubes = match side { Side::In => tubes(b,&uses,faces,d,join)?,Side::Out => Vec::new() };
    for fi in (0..b.faces().len()).filter(|&f| faces[f]) {
        // (a face a tube of its surface holds: the first of the tube's faces is swept for them all)
        let held = tubes.iter().find(|t| t.faces.contains(&fi));
        if held.is_some_and(|t| t.faces[0] != fi) { continue }
        let over = held.map(|t| t.over);
        if let Some(p) = slabs.get(&fi) {
            out.push((By::Face(fi),(format!("the slab of {}",face_name(b,fi)),named(p.clone(),b.faces()[fi].name.clone()))));
            continue
        }
        // inside, a wall's moved face runs on across a face left open until it meets it
        let (across,opening) = match side {
            Side::In => (open_sides(b,&uses,fi,faces,over),b.faces()[fi].loops.iter().flatten().any(|c| uses[c.edge.index()].iter().any(|&(g,_)| !faces[g]))),
            Side::Out => ([false;4],false),
        };
        if let Some(p) = sweep(b,fi,s,Reach {across,cut_at_axis:true,opening,over})? {
            let what = format!("the sweep of {}",face_name(b,fi));
            let p = match held { Some(t) => t.trimmed(p).map_err(|m| m.saying(|m| format!("{what}, met by the walls it runs into: {m}")))?,None => p };
            out.push((By::Face(fi),(what,named(p,b.faces()[fi].name.clone()))));
        }
    }
    // a join is no face's: its faces unnamed, whatever the solid it was built as called them
    let met: BTreeSet<EdgeId> = tubes.iter().flat_map(|t| t.met.iter().copied()).collect();
    out.extend(joins(b,&uses,faces,side,d,join,Of::Solid,&met)?.into_iter().map(|(by,(what,p))| (by,(what,named(p,"")))));
    if side == Side::In && join == Join::Round && faces.contains(&false) {
        let made: BTreeSet<By> = out.iter().map(|m| m.0).collect();
        out.extend(rims(b,&uses,faces,d,&made,&slabs)?);
    }
    Ok(out)
}

/// How far a slab stands out past its face, as a share of the distance it is swept in (`slabs`).
const PROUD: f64 = 0.25;

/// **A sheet's face within a solid is swept as a slab run on past its edges** (`owned_pieces`,
/// `Side::In`): where every edge of a spline sheet's face is convex and the face is the whole of a
/// box of its parameters, the face's sheet run on past each side along its rate there
/// (`Net::run_on`) far enough that its copy `d` in has left the solid, swept from a quarter of `d`
/// *outside* the face to `d` within it. The slab holds the face's own sweep, and takes no point the
/// shrinking keeps: the sheet run on lies outside the solid, so the normal from a point of it to a
/// point of the solid crosses the boundary on its way, and that point is within `d` of the
/// boundary. And it stands clear of the solid everywhere but where its far side crosses it: the
/// face's own sweep starts on the face and its walls on the face's edges, where its neighbours'
/// lie too, a contact along a curve of each face that no Boolean settles.
///
/// A plane beside such a face is swept as the slab of a rectangle past the whole solid, where the
/// solid lies all to one side of it (read off its corners and its sheets' poles, whose hull holds
/// them): its prism's walls would stand on the same edges.
///
/// Neither runs on past an edge of a face left open it leans in over (`leans_over`): the boundary
/// the normal crosses there is the open face, and the point may be farther than `d` from every
/// kept one. The slab ends square along that edge, and the edge's tube (`rims`) holds the rest.
fn slabs(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],d: f64) -> Result<BTreeMap<usize,Brep>,KernelError> {
    let mut out = BTreeMap::new();
    if !b.faces().iter().any(|f| matches!(f.surface,Surface::BSpline(..))) { return Ok(out) }
    let located = super::query::Located::new(b,tolerance(b.size()));
    for (fi,f) in b.faces().iter().enumerate().filter(|&(fi,_)| faces[fi]) {
        let Surface::BSpline(_,ref net) = f.surface else { continue };
        let Some(net) = run_on(b,uses,faces,&located,fi,net,d)? else { continue };
        let s = if f.reversed { [-PROUD*d,d] } else { [-d,PROUD*d] };
        // (a sheet that folds as it moves is refused by its own sweep, naming where)
        let Ok(mut slab) = carried_sweep(&super::build::sheet(net)?,0,s).map(Brep::edit) else { continue };
        let src = FaceId::new(fi);
        let mut history = vec![FaceSource::Offset {face:src,reversed:true},FaceSource::Offset {face:src,reversed:false}];
        if f.reversed { history.swap(0,1); }
        history.resize(slab.faces().len(),FaceSource::Generated {parents:vec![src]});
        slab.set_history(history);
        out.insert(fi,slab.finish());
    }
    // the points whose hull holds the solid: its corners and its sheets' poles
    let mut hull: Vec<V> = b.vertices().iter().map(|v| v.p).collect();
    for f in b.faces() { match f.surface {
        Surface::Plane(_) => {}
        Surface::BSpline(_,ref net) if net.weights.is_none() => hull.extend(net.poles.iter().flatten()),
        _ => return Ok(out),
    } }
    let beside = |fi: usize| b.faces()[fi].loops.iter().flatten().any(|c| uses[c.edge.index()].iter().any(|(g,_)| out.contains_key(g)));
    let planes: Vec<usize> = (0..b.faces().len()).filter(|&fi| faces[fi] && matches!(b.faces()[fi].surface,Surface::Plane(_)) && beside(fi)).collect();
    for fi in planes {
        let f = &b.faces()[fi];
        let Surface::Plane(fr) = f.surface else { unreachable!("a plane's face") };
        let n = scale(fr.z,if f.reversed { -1. } else { 1. });
        if hull.iter().any(|&p| dot(sub(p,fr.o),n) > tolerance(b.size())) { continue }
        let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
        for &p in &hull { let l = fr.local(p); for k in 0..2 { lo[k] = lo[k].min(l[k]-d); hi[k] = hi[k].max(l[k]+d); } }
        let at = |u: f64,v: f64| add(fr.o,add(scale(fr.x,u),scale(fr.y,v)));
        let mut ring = vec![at(lo[0],lo[1]),at(hi[0],lo[1]),at(hi[0],hi[1]),at(lo[0],hi[1])];
        if !ended_leaning(b,uses,faces,fi,n,&mut ring)? { continue }
        if f.reversed { ring.reverse(); }
        out.insert(fi,sourced(f,fi,prism(&profile(fr.o,n,vec![polygon(&ring,tolerance(b.size()))]),-d,PROUD*d)?));
    }
    Ok(out)
}

/// Whether the kept face `kept` leans in over the face `open` left open beyond its edge `e`: their
/// outward normals within a right angle somewhere along it, so that a point of the solid past the
/// edge is nearer the edge than the face.
fn leans_over(b: &Brep,e: EdgeId,kept: usize,open: usize) -> Result<bool,KernelError> {
    let e = &b[e];
    let EdgeCurve::Curve(c) = &e.curve else { return Ok(false) };
    for j in 0..=8 {
        let p = c.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/8.);
        if dot(outward(b,kept,p)?,outward(b,open,p)?) > 1e-9 { return Ok(true) }
    }
    Ok(false)
}

/// The convex polygon `ring` in the plane of face `fi` (outward normal `n`, the ring turning about
/// it) cut off along each edge the face leans in over an open face by (`leans_over`), and whether it
/// could be: not where such an edge is not straight or the face crosses its line.
fn ended_leaning(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],fi: usize,n: V,ring: &mut Vec<V>) -> Result<bool,KernelError> {
    let tol = tolerance(b.size());
    let along = |e: &super::topo::Edge| -> Vec<V> { match &e.curve {
        EdgeCurve::Curve(c) => (0..=16).map(|j| c.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/16.)).collect(),
        EdgeCurve::Degenerate => Vec::new(),
    } };
    for c in b.faces()[fi].loops.iter().flatten() {
        let Some(&(g,_)) = uses[c.edge.index()].iter().find(|&&(g,_)| g != fi && !faces[g]) else { continue };
        if !leans_over(b,c.edge,fi,g)? { continue }
        let pts = along(&b[c.edge]);
        let (o,z) = (pts[0],pts[pts.len()-1]);
        if distance(o,z) <= tol { return Ok(false) }
        let walk = scale(unit(sub(z,o)),if c.reversed { -1. } else { 1. });
        // into the face from the edge
        let into = cross(n,walk);
        let within = |p: V| dot(sub(p,o),into);
        if pts.iter().any(|&p| within(p).abs() > tol) { return Ok(false) }
        if b.faces()[fi].loops.iter().flatten().any(|c| along(&b[c.edge]).iter().any(|&p| within(p) < -tol)) { return Ok(false) }
        *ring = clipped(ring,&within);
    }
    Ok(true)
}

/// The sheet of face `fi` (`net`) run on past each of its sides until its copy `d` in has left the
/// solid (`slabs`), but not past a side it leans in over an open face by (`leans_over`); none where
/// it is no whole box of the sheet's parameters, an edge of it is not convex or turns too slowly
/// for a slab to leave by, or the sheet run on comes back into the solid.
fn run_on(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],located: &super::query::Located,fi: usize,net: &super::nurbs::Net,d: f64) -> Result<Option<super::nurbs::Net>,KernelError> {
    /// The slowest an edge may turn: the slab reaches past it by the distance over its tangent.
    const TURNED: f64 = 4.;
    let f = &b.faces()[fi];
    let [_] = f.loops[..] else { return Ok(None) };
    let Some((us,vs)) = iso_box(b,f) else { return Ok(None) };
    let (surface,bounds) = (&f.surface,[us,vs]);
    let eps = 1e-9*(1.+us[1].abs().max(vs[1].abs()));
    // how far each side runs on, in the parameter across it
    let mut by = [[0f64;2];2];
    // and the sides it ends at
    let mut ends = [[false;2];2];
    for c in f.loops.iter().flatten() {
        let e = &b[c.edge];
        let (EdgeCurve::Curve(curve),[(fa,ra),(fb,rb)]) = (&e.curve,&uses[c.edge.index()][..]) else { return Ok(None) };
        if fa == fb { return Ok(None) }
        let (g,reversed) = if *fa == fi { (*fb,*ra) } else { (*fa,*rb) };
        // the side of the box the edge is
        let mid = c.pcurve.at(0.5*(e.t[0]+e.t[1]),e,surface,b.vertices());
        let Some((k,end)) = (0..2).flat_map(|k| [(k,0),(k,1)]).find(|&(k,end)| (mid[k]-bounds[k][end]).abs() <= eps) else { return Ok(None) };
        ends[k][end] |= !faces[g] && leans_over(b,c.edge,fi,g)?;
        for j in 0..=8 {
            let t = e.t[0]+(e.t[1]-e.t[0])*j as f64/8.;
            let uv = c.pcurve.at(t,e,surface,b.vertices());
            let p = curve.point(t);
            let walk = scale(unit(curve.tangent(t)),if reversed { -1. } else { 1. });
            let (n,m) = (outward(b,fi,p)?,outward(b,g,p)?);
            // into each face from the edge, square to it: a convex edge turns the second away
            let (own,other) = (cross(n,walk),cross(walk,m));
            let sine = -dot(other,n);
            if !(sine > 1e-3) { return Ok(None) }
            let past = d*(0.5+(-dot(own,other)/sine).max(0.));
            if past > TURNED*d { return Ok(None) }
            let (_,su,sv) = surface.d1(uv);
            let rate = dot([su,sv][k],own).abs();
            if !(rate > 0.) { return Ok(None) }
            by[k][end] = by[k][end].max(past/rate);
        }
    }
    let mut out = net.segment(us,vs);
    for k in 0..2 { for end in 0..2 {
        if !(by[k][end] > 0.) { return Ok(None) }
        if ends[k][end] { by[k][end] = 0.; continue }
        let Some(on) = out.run_on(k,end == 1,by[k][end]) else { return Ok(None) };
        out = on;
    } }
    // the sheet run on, outside the solid all over
    let grid = |k: usize| -> Vec<(f64,bool)> {
        let ([a,z],[lo,hi]) = (bounds[k],by[k]);
        (0..4).map(|j| (a-lo*(4-j) as f64/4.,lo > 0.)).chain((0..=8).map(|j| (a+(z-a)*j as f64/8.,false)))
            .chain((1..=4).map(|j| (z+hi*j as f64/4.,hi > 0.))).collect()
    };
    let (gu,gv) = (grid(0),grid(1));
    let back = gu.iter().flat_map(|u| gv.iter().map(move |v| (u,v))).filter(|(u,v)| u.1 || v.1)
        .any(|(u,v)| located.solid_place(out.point(u.0,v.0)) == super::query::Place::In);
    Ok((!back).then_some(out))
}

/// A box of a surface's parameters: `([u0, u1], [v0, v1])`.
type UvBox = ([f64;2],[f64;2]);

/// The faces a cylinder's or a cone's band holds, swept as one (`tubes`), and the box of its
/// parameters the band is swept over; what is cut from the band, the insides of the walls it runs
/// into, each a cylinder moved in, over its `v`; and the edges it meets those along.
struct Tube { faces: Vec<usize>,over: UvBox,less: Vec<(Frame,f64,[f64;2])>,met: Vec<EdgeId> }

impl Tube {
    /// `swept`, the band's sweep, less the insides of the walls it runs into.
    fn trimmed(&self,mut swept: Brep) -> Result<Brep,KernelError> {
        for (f,r,[v0,v1]) in &self.less {
            swept = combined(&swept,&prism(&disc(f.o,f.z,*r),*v0,*v1)?,Op::Cut,0.)?;
        }
        Ok(swept)
    }
}

/// Faces of one cylinder or cone, one side of it the material's: the box of its parameters that
/// holds them, which of its two sides across the axis an edge runs along, and their edges.
struct Band { faces: Vec<usize>,over: UvBox,square: [bool;2],edges: Vec<EdgeId> }

/// **A wall other walls break is swept as the band it was cut from** (`owned_pieces`, `Side::In`):
/// where a cylinder's or a cone's faces (all on the one surface, one side of it the material's, one
/// name) do not fill a band of it, the band is swept whole, if what is missing of it is one of two
/// things.
///
/// - **Outside the solid**, as a bore's wall is missing where another bore crosses it. The band takes
///   nothing the shrinking keeps, by the argument of `slabs`: the normal from a missing point to a
///   point of the solid crosses the boundary on its way, so that point is within `d` of the boundary;
///   and with faces left open, where no missing point is within `d` of one, the boundary crossed is
///   a kept face's.
/// - **Within another wall**, joined sharp (`Join::Sharp`), as a pipe's side is missing where a branch
///   leaves it: inside a cylinder whose faces meet these in a concave edge. The two moved walls part
///   there and are extended until they meet, so what the band takes past its own faces is what lies
///   outside the other wall moved in: the band is swept less the other's inside, moved in by `d`
///   (`Tube::less`), and the edge needs no other join.
///
/// The band is bounded by circles, where the faces' own sweeps would stand walls along the curves the
/// walls cross in: two walls share those, and where equal cylinders' crossings meet, they touch at a
/// point with one normal, which no Boolean settles.
fn tubes(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],d: f64,join: Join) -> Result<Vec<Tube>,KernelError> {
    let broken = |fi: usize| faces[fi] && matches!(b.faces()[fi].surface,Surface::Cylinder(..) | Surface::Cone(..)) && iso_box(b,&b.faces()[fi]).is_none();
    let tol = tolerance(b.size());
    // the broken faces, by the surface they lie on
    let mut walls: Vec<Vec<usize>> = Vec::new();
    for fi in (0..b.faces().len()).filter(|&f| broken(f)) {
        let f = &b.faces()[fi];
        let one = |w: &&mut Vec<usize>| { let g = &b.faces()[w[0]];
            g.name.is(&f.name) && g.reversed == f.reversed && dot(g.surface.frame().z,f.surface.frame().z) > 0. && super::ssi::same(&g.surface,&f.surface,tol) };
        match walls.iter_mut().find(one) { Some(w) => w.push(fi),None => walls.push(vec![fi]) }
    }
    if walls.is_empty() { return Ok(Vec::new()) }
    let located = super::query::Located::new(b,tol);
    let open: Vec<usize> = (0..b.faces().len()).filter(|&f| !faces[f]).collect();
    let open = if open.is_empty() { None } else { Some(sheet_of(b,&open)?) };
    let open = open.as_ref().map(|o| super::query::Located::new(o,tol));
    let bands: Vec<Option<Band>> = walls.iter().map(|w| band(b,w)).collect();
    let mut out = Vec::new();
    for (k,w) in walls.iter().enumerate() {
        let whole = match &bands[k] {
            Some(own) => {
                let others: Vec<&Band> = bands.iter().enumerate().filter(|&(j,_)| j != k && join == Join::Sharp).filter_map(|(_,o)| o.as_ref()).collect();
                tube_of(b,uses,own,&others,&located,open.as_ref(),d)?
            }
            None => None,
        };
        // all the surface's faces as one band, or else each alone
        match whole {
            Some(t) => out.push(t),
            None if w.len() > 1 => for &fi in w {
                if let Some(own) = band(b,&[fi]) { out.extend(tube_of(b,uses,&own,&[],&located,open.as_ref(),d)?); }
            },
            None => {}
        }
    }
    // an edge is met only by two walls each extended over it: a wall whose other is not swept so is not
    // either, and the edge is joined as any is (or refused)
    loop {
        let one = |t: &Tube,k: usize| t.met.iter().all(|e| out.iter().enumerate().any(|(j,o): (usize,&Tube)| j != k && o.met.contains(e)));
        let Some(k) = (0..out.len()).find(|&k| !one(&out[k],k)) else { break };
        out.remove(k);
    }
    Ok(out)
}

/// The band of a cylinder or a cone the faces `own` of it lie on (`tubes`): none where not one of
/// them goes round the axis. A side of it no edge runs along stands clear of the edges that come
/// near it, by more than they could bow between the points read.
fn band(b: &Brep,own: &[usize]) -> Option<Band> {
    /// The points an edge is read at.
    const STEPS: usize = 64;
    let surface = &b.faces()[own[0]].surface;
    let (mut runs,mut step,mut start): (Vec<[f64;2]>,f64,Option<f64>) = (Vec::new(),0.,None);
    let mut edges: Vec<EdgeId> = Vec::new();
    for &g in own {
        let f = &b.faces()[g];
        let mut turn = [f64::INFINITY,f64::NEG_INFINITY];
        for c in f.loops.iter().flatten() {
            let e = &b[c.edge];
            let EdgeCurve::Curve(curve) = &e.curve else { return None };
            let (mut run,mut was): ([f64;2],Option<V>) = ([f64::INFINITY,f64::NEG_INFINITY],None);
            for j in 0..=STEPS {
                let t = e.t[0]+(e.t[1]-e.t[0])*j as f64/STEPS as f64;
                let (p,u) = (curve.point(t),c.pcurve.at(t,e,&f.surface,b.vertices())[0]);
                turn = [turn[0].min(u),turn[1].max(u)];
                let v = surface.inverse(p)[1];
                run = [run[0].min(v),run[1].max(v)];
                if let Some(q) = was { step = step.max(distance(p,q)); }
                was = Some(p);
            }
            runs.push(run);
            edges.push(c.edge);
        }
        if turn[1]-turn[0] >= TAU-1e-9 { start = start.or(Some(turn[0])); }
    }
    let start = start?;
    let [mut lo,mut hi] = [runs.iter().map(|r| r[0]).fold(f64::INFINITY,f64::min),runs.iter().map(|r| r[1]).fold(f64::NEG_INFINITY,f64::max)];
    let eps = 1e-9*(1.+lo.abs().max(hi.abs()));
    let square = [runs.iter().any(|r| r[1]-lo <= eps),runs.iter().any(|r| hi-r[0] <= eps)];
    if !square[0] { lo -= step; }
    if !square[1] { hi += step; }
    Some(Band {faces:own.to_vec(),over:([start,start+TAU],[lo,hi]),square,edges})
}

/// **The inside of the wall `wall` moved in by `d`**, a cylinder about its axis over a stretch of it,
/// as far as the wall `own` it meets along the concave edges `met` needs it (`tubes`): over the
/// wall's own stretch, and past a side that is no circle of it on to a circle within `own` moved in,
/// past where the two moved walls meet. None where either is no cylinder with its material inside, or
/// no such circle is found just past there.
fn inside(b: &Brep,wall: &Band,own: &Band,met: &[EdgeId],d: f64) -> Option<(Frame,f64,[f64;2])> {
    let cylinder = |w: &Band| { let f = &b.faces()[w.faces[0]]; match f.surface { Surface::Cylinder(fr,r) if !f.reversed && r > d => Some((fr,r)),_ => None } };
    let ((f,r),(g,q)) = (cylinder(wall)?,cylinder(own)?);
    let mut run = wall.over.1;
    if wall.square == [true;2] { return Some((f,r-d,run)) }
    // along the edges, where the moved walls meet: stepped to from the edge in the two normals' plane
    let off = |f: &Frame,p: V| { let l = f.local(p); let w = l[0].dhypot(l[1]); (w,f.dir([l[0]/w,l[1]/w,0.])) };
    let (mut lo,mut hi) = (f64::INFINITY,f64::NEG_INFINITY);
    for &e in met {
        let e = &b[e];
        for j in 0..=64 {
            let mut p = e.point(e.t[0]+(e.t[1]-e.t[0])*j as f64/64.,b.vertices());
            for _ in 0..32 {
                let ((w,m),(x,n)) = (off(&f,p),off(&g,p));
                let (a,c) = (r-d-w,q-d-x);
                if a.abs().max(c.abs()) <= 1e-12*b.size() { break }
                let k = dot(m,n);
                let det = 1.-k*k;
                // (normals all but one: the two walls touch there, and either's step is the other's)
                p = add(p,if det > 1e-9 { add(scale(m,(a-k*c)/det),scale(n,(c-k*a)/det)) } else { scale(m,a) });
            }
            let v = f.local(p)[2];
            (lo,hi) = (lo.min(v),hi.max(v));
        }
    }
    for (side,ends) in [(0,[lo-0.25*d,lo]),(1,[hi+0.25*d,hi])] {
        if wall.square[side] { continue }
        // the circle it ends at, wholly within the other wall moved in: a cylinder's inside is
        // convex. Past where they meet, or just there where the two are as wide (an equal tee's
        // branch ends on the run's axis, its circle touching the run's sides)
        let clear = |past: f64,by: f64| (0..64).all(|j| { let (s,c) = (TAU*j as f64/64.).dsin_cos(); off(&g,f.at([(r-d)*c,(r-d)*s,past])).0 <= q-d+by });
        run[side] = if clear(ends[0],-1e-3*d) { ends[0] } else if clear(ends[1],tolerance(b.size())) { ends[1] } else { return None };
    }
    Some((f,r-d,run))
}

/// The band `own` as `tubes` sweeps it, where what it holds besides its faces lies outside the solid
/// and farther than `d` from the faces `open`, or within one of `others` its faces meet in a concave
/// edge: none where it does not.
///
/// Read by cells of the band, halved until no other face of the solid reaches one, so that it lies
/// wholly in the faces swept or outside the solid (or wholly within it, and the band is not swept),
/// or it lies within another wall, or it is no wider than `LEAST` of `d` beside one of the faces'
/// edges; and where one comes to the square of that share settled by none of them, a wall all but
/// touching the band, the band is not swept. A cell beside an edge could hide only a point of the
/// band inside the solid that near the edge, and so take no point farther than `d` from the solid's
/// boundary by more than `(LEAST d)² / d`.
fn tube_of(b: &Brep,uses: &[Vec<(usize,bool)>],own: &Band,others: &[&Band],located: &super::query::Located,open: Option<&super::query::Located>,d: f64) -> Result<Option<Tube>,KernelError> {
    /// The narrowest cell read, as a share of `d`.
    const LEAST: f64 = 1./32.;
    let Band {over:(us,vs),..} = *own;
    let surface = &b.faces()[own.faces[0]].surface;
    let mut t = Tube {faces:own.faces.clone(),over:own.over,less:Vec::new(),met:Vec::new()};
    for wall in others {
        let mut met = Vec::new();
        for &e in own.edges.iter().filter(|e| wall.edges.contains(e)) {
            let [(fa,ra),(fb,_)] = uses[e.index()][..] else { continue };
            let EdgeCurve::Curve(c) = &b[e].curve else { continue };
            let s = 0.5*(b[e].t[0]+b[e].t[1]);
            let (p,s) = (c.point(s),unit(c.tangent(s)));
            let crease = Crease {faces:[fa,fb],normals:[outward(b,fa,p)?,outward(b,fb,p)?],tangent:if ra { scale(s,-1.) } else { s }};
            if !crease.smooth() && crease.parts(Side::In) { met.push(e); }
        }
        if met.is_empty() { continue }
        let Some(within) = inside(b,wall,own,&met,d) else { continue };
        t.less.push(within);
        t.met.extend(met);
    }
    // the band's least and greatest distance from its axis
    let axis = surface.frame();
    let [near,wide] = { let r = vs.map(|v| { let l = axis.local(surface.point([0.,v])); l[0].dhypot(l[1]) }); [r[0].min(r[1]),r[0].max(r[1])] };
    let rest: Vec<usize> = (0..b.faces().len()).filter(|g| !own.faces.contains(g)).collect();
    // whether a surface stands clear of the band all over the `reach` about its point `p`, whose
    // normal there is `n`: off it by more than a path of that length along the band can close on it,
    // starting as the two normals lie and bending as both do; and so a face, or farther off than that
    let apart = |s: &Surface,p: V,n: V,reach: f64| -> bool {
        if !matches!(s,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)) { return false }
        let off = s.implicit(p).abs();
        if off > reach { return true }
        let bend = match *s { Surface::Plane(_) => 0.,Surface::Cylinder(_,r) | Surface::Sphere(_,r) if r > 2.*reach => 1./(r-2.*reach),_ => return false };
        let Some(m) = s.normal(s.inverse(p)) else { return false };
        near > 0. && off > reach*(norm(cross(n,m))+reach*(bend+1./near))
    };
    let clear = |g: usize,p: V,n: V,reach: f64| located.face_gap(g,p) > reach || apart(&b.faces()[g].surface,p,n,reach);
    // whether a point's `reach` along the band lies within a wall it runs into
    let within = |p: V,n: V,reach: f64| t.less.iter().any(|&(f,r,[v0,v1])| {
        let l = f.local(p);
        l[0].dhypot(l[1]) < r+d && v0+reach <= l[2] && l[2]+reach <= v1 && apart(&Surface::Cylinder(f,r+d),p,n,reach)
    });
    // whether the normal inward from there, as deep as the wall, may enter one it does not run into
    let third = |p: V,n: V,reach: f64| !t.less.is_empty() && others.iter().filter(|w| !w.edges.iter().any(|e| t.met.contains(e))).any(|w| {
        let Surface::Cylinder(f,r) = b.faces()[w.faces[0]].surface else { return true };
        let (a,c) = (f.local(p),f.local(sub(p,scale(n,d))));
        let k = { let m = sub(c,a); let q = m[0]*m[0]+m[1]*m[1]; if q > 0. { (-(a[0]*m[0]+a[1]*m[1])/q).clamp(0.,1.) } else { 0. } };
        (a[0]+k*(c[0]-a[0])).dhypot(a[1]+k*(c[1]-a[1])) < r+reach
            && a[2].min(c[2])-reach < w.over.1[1] && a[2].max(c[2])+reach > w.over.1[0]
    });
    let mut cells: Vec<[Uv;2]> = Vec::new();
    for i in 0..8 { cells.push([[us[0]+TAU*i as f64/8.,vs[0]],[us[0]+TAU*(i+1) as f64/8.,vs[1]]]); }
    while let Some([a,z]) = cells.pop() {
        let (du,dv) = ((z[0]-a[0])*wide,z[1]-a[1]);
        let (mid,reach) = ([0.5*(a[0]+z[0]),0.5*(a[1]+z[1])],0.5*du.dhypot(dv)+tolerance(b.size()));
        let p = surface.point(mid);
        let Some(n) = surface.normal(mid) else { return Ok(None) };
        let on = || own.faces.iter().any(|&g| located.face_place(g,p) != super::query::Place::Out);
        let far = |r: f64| open.is_none_or(|o| o.nearest_unsigned(p,d+r).is_none());
        if within(p,n,reach) {
            if third(p,n,reach) { if reach <= LEAST*d { return Ok(None) } } else { continue }
        }
        if rest.iter().all(|&g| clear(g,p,n,reach)) {
            if on() { continue }
            if located.solid_place(p) != super::query::Place::Out { return Ok(None) }
            if far(reach) { continue }
        } else if located.nearest_unsigned(p,reach).is_none() && located.solid_place(p) == super::query::Place::Out && far(reach) { continue }
        if reach <= LEAST*d {
            // astride a wall it runs into, where the band comes out past it: in it, or outside
            let astride = t.less.iter().any(|&(f,r,[v0,v1])| { let l = f.local(p); (l[0].dhypot(l[1])-r-d).abs() <= 2.*reach && v0 <= l[2] && l[2] <= v1 });
            if astride && !third(p,n,reach) && (on() || located.solid_place(p) != super::query::Place::In || t.less.iter().any(|&(f,r,_)| { let l = f.local(p); l[0].dhypot(l[1]) <= r+d })) { continue }
            let beside = own.edges.iter().any(|&e| nearest_within(&b[e].curve,b[e].t,b[b[e].v[0]].p,p,2.*reach).is_some());
            if beside && (on() || !t.less.is_empty() || far(0.)) { continue }
            if reach <= LEAST*LEAST*d { return Ok(None) }
        }
        let (mut l,mut r) = ([a,z],[a,z]);
        let k = usize::from(dv > du);
        l[1][k] = mid[k];
        r[0][k] = mid[k];
        cells.extend([l,r]);
    }
    Ok(Some(t))
}

/// **What a wall within a solid keeps about its openings** (`Side::In`, round joins): what lies
/// within `d` of a kept face past where its sweep ends, beside a face left open, which no wall of
/// the open face covers.  Along a convex edge between a kept face and an open one whose faces lean
/// over each other (their outward normals within a right angle: a wall leaning in over the
/// opening), or run on smoothly one into the other (a round's edge on an open top), a point of the
/// solid past the kept face's edge is nearer the edge than the face, so the tube about the edge; and at each vertex of an edge between a kept face and an open one
/// where a tube about such an edge ends (this one, or a concave edge's join: a boss's foot on an
/// open top) and no corner was joined, the ball about the vertex.  Each lies within `d` of the
/// kept face, so adding one never adds a point that is not the wall's.  `made` says the joins
/// already made.
fn rims(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],d: f64,made: &BTreeSet<By>,slabs: &BTreeMap<usize,Brep>) -> Result<Vec<(By,Piece)>,KernelError> {
    let mut out = Vec::new();
    let tol = tolerance(b.size());
    let mut tubed: BTreeSet<VertexId> = BTreeSet::new();
    for (ei,e) in b.edges().iter().enumerate() {
        let [(fa,ra),(fb,_)] = uses[ei][..] else { continue };
        if fa == fb || faces[fa] == faces[fb] { continue }
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let e_id = EdgeId::new(ei);
        if made.contains(&By::Edge(e_id)) {
            tubed.extend(e.v);
            continue
        }
        let mid = 0.5*(e.t[0]+e.t[1]);
        let p = c.point(mid);
        let t = unit(c.tangent(mid));
        let crease = Crease {faces:[fa,fb],normals:[outward(b,fa,p)?,outward(b,fb,p)?],tangent:if ra { scale(t,-1.) } else { t }};
        let (kept,open) = if faces[fa] { (fa,fb) } else { (fb,fa) };
        // (a slab runs on past the edge, over all that is nearest it, but where it leans in over
        // the opening)
        let slab = slabs.contains_key(&kept);
        if slab && !leans_over(b,e_id,kept,open)? { continue }
        if crease.smooth() {
            // (a cylinder or a cone runs straight on across its end: `open_sides`)
            if matches!(b.faces()[kept].surface,Surface::Cylinder(..) | Surface::Cone(..)) && !matches!(c,Curve::Line {..}) { continue }
        } else if !slab && (!crease.parts(Side::Out) || dot(crease.normals[0],crease.normals[1]) <= 1e-9) { continue }
        let what = format!("the rim of {} at {}, left open",face_name(b,kept),face_name(b,open));
        let piece = tube(c,e.t,d,Some(add(crease.normals[0],crease.normals[1])),tol).map_err(|no| KernelError::from(no).saying(|no| format!("{what}: {no}")))?;
        tubed.extend(e.v);
        out.push((By::Edge(e_id),(what,named(piece,""))));
    }
    let face_at = faces_at(b);
    for v in tubed {
        if made.contains(&By::Corner(v)) { continue }
        let (Some(fs),p) = (face_at.get(&v),b[v].p) else { continue };
        let what = format!("the corner at {p:?} beside a face left open");
        let ball = corner_ball(b,fs,p,Side::In.sign(),d).map_err(|m| m.saying(|m| format!("{what}: {m}")))?;
        out.push((By::Corner(v),(what,named(ball,""))));
    }
    Ok(out)
}

/// The faces of `b` at each of its vertices.
fn faces_at(b: &Brep) -> BTreeMap<VertexId,BTreeSet<usize>> {
    let mut face_at: BTreeMap<VertexId,BTreeSet<usize>> = BTreeMap::new();
    for (fi,f) in b.faces().iter().enumerate() {
        for c in f.loops.iter().flatten() { for v in b[c.edge].v { face_at.entry(v).or_default().insert(fi); } }
    }
    face_at
}

/// The ball of radius `d` about a corner `p` of the faces `fs`, its poles along their mean outward
/// normal times `sign`: in the middle of what the ball keeps and off the circles where the tubes
/// end on it, since a meeting through a sphere's pole is read less exactly than one clear of it (a
/// known limit of the Booleans).
fn corner_ball(b: &Brep,fs: &BTreeSet<usize>,p: V,sign: f64,d: f64) -> Result<Brep,KernelError> {
    let mean = fs.iter().filter_map(|&f| b.faces()[f].outward(p)).fold([0.;3],add);
    sphere(p,if norm(mean) > 1e-6 { scale(mean,sign) } else { [0.36,0.48,0.8] },d)
}

/// Face `fi`'s outward normal at `p` on it, or a refusal naming it.
fn outward(b: &Brep,fi: usize,p: V) -> Result<V,KernelError> {
    b.faces()[fi].outward(p).ok_or_else(|| KernelError::failed(format!("{} has no normal at {p:?}",face_name(b,fi))))
}

/// The outward normals of the faces `faces` at `p`, turned to `side`: three only.
fn normals_to(b: &Brep,faces: &[usize],p: V,side: Side,what: &str) -> Result<[V;3],KernelError> {
    let [a,c,e] = faces[..] else { return Err(KernelError::failed(format!("no {what} of {} faces yet: one of three is",faces.len()))) };
    Ok([outward(b,a,p)?,outward(b,c,p)?,outward(b,e,p)?].map(|n| scale(n,side.sign())))
}

/// An edge between two faces, read at a point of it: its faces, their outward normals there, and
/// the edge's tangent as the first face's loop walks it.
struct Crease { faces: [usize;2],normals: [V;2],tangent: V }

impl Crease {
    /// Whether the faces meet smoothly there, their normals one.
    fn smooth(&self) -> bool { norm(cross(self.normals[0],self.normals[1])) <= 1e-9 && dot(self.normals[0],self.normals[1]) > 0. }
    /// Whether the faces part to `side` there: the second face turns away from the first's normal
    /// (a convex edge) for `Side::Out`, toward it (a concave edge) for `Side::In`.
    fn parts(&self,side: Side) -> bool {
        // the direction into the second face from the edge, the material on the left of its walk
        let into = cross(self.normals[1],scale(self.tangent,-1.));
        let concave = dot(into,self.normals[0]) > 0.;
        match side { Side::Out => !concave,Side::In => concave }
    }
}

/// Each edge's uses: the faces whose loops walk it, and whether each walks it against its curve.
fn uses(b: &Brep) -> Vec<Vec<(usize,bool)>> {
    let mut uses = vec![Vec::new();b.edges().len()];
    for (fi,f) in b.faces().iter().enumerate() { for c in f.loops.iter().flatten() { uses[c.edge.index()].push((fi,c.reversed)); } }
    uses
}

/// What the faces offset are: a solid's (every edge of one of them is the solid's, the points
/// nearest an edge or a corner are joined whichever faces it bounds, and a corner of no crease —
/// a cone's apex — is a ball), or a sheet's (only the creases between two of its faces are
/// joined, its rims swept straight along the normals).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
enum Of { Solid,Sheet }

/// The joins of the faces `faces` marks of `b` moved `d` to `side`, where they part: along each
/// crease that turns away to that side, a tube (`Join::Round`) or a kite's prism (`Join::Sharp`);
/// at each corner the points nearest which are nearest it, a ball or the corner's parallelepiped.
/// The edges `met` need none: their faces' own pieces are extended until they meet (`tubes`).
fn joins(b: &Brep,uses: &[Vec<(usize,bool)>],faces: &[bool],side: Side,d: f64,join: Join,of: Of,met: &BTreeSet<EdgeId>) -> Result<Vec<(By,Piece)>,KernelError> {
    let mut out = Vec::new();
    let tol = tolerance(b.size());
    // each vertex's creases: the tangent each leaves it by, whether it is joined, its faces
    let mut at: BTreeMap<VertexId,Vec<(V,bool,[usize;2])>> = BTreeMap::new();
    let mut done: BTreeSet<VertexId> = met.iter().flat_map(|&e| b[e].v).collect();
    for (ei,e) in b.edges().iter().enumerate() {
        let [(fa,ra),(fb,_)] = uses[ei][..] else { continue };
        let both = faces[fa] && faces[fb];
        let wanted = match of { Of::Sheet => both,Of::Solid => faces[fa] || faces[fb] };
        if fa == fb || !wanted { continue }
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let mid = 0.5*(e.t[0]+e.t[1]);
        let p = c.point(mid);
        let t = unit(c.tangent(mid));
        let crease = Crease {faces:[fa,fb],normals:[outward(b,fa,p)?,outward(b,fb,p)?],tangent:if ra { scale(t,-1.) } else { t }};
        if crease.smooth() { continue }
        let parts = crease.parts(side);
        for (k,&v) in e.v.iter().enumerate() {
            let tk = unit(c.tangent(e.t[k]));
            at.entry(v).or_default().push((if k == 0 { tk } else { scale(tk,-1.) },parts,[fa,fb]));
        }
        if !parts || met.contains(&EdgeId::new(ei)) { continue }
        for v in e.v { done.remove(&v); }
        let what = format!("the join of {} and {}",face_name(b,fa),face_name(b,fb));
        let closed = e.v[0] == e.v[1];
        let made = match join {
            // a solid's points within `d` of the edge are all of the tube; where the tube cannot be
            // built (it would fold where the edge turns tighter than `d`), the sector its faces'
            // normals span, which is all of it a point nearest the edge stands in
            Join::Round if of == Of::Solid => tube(c,e.t,d,Some(scale(add(crease.normals[0],crease.normals[1]),-side.sign())),tol).or_else(|no| match no {
                Tubeless::Folds(why) => sectors(b,[fa,fb],side,c,e.t,d,closed,true).map_err(|w| why.saying(|why| format!("{why}; nor its faces' sector: {}",w.msg))),
                Tubeless::Not(why) => Err(why),
            }),
            // a sheet's, only the wedge between its two moved faces (the rest lies across the
            // sheet or within a face's sweep)
            Join::Round => match c {
                Curve::Line {..} | Curve::Circle(..) => wedge(c,e.t,d,crease.normals.map(|n| scale(n,side.sign()))),
                _ => sectors(b,[fa,fb],side,c,e.t,d,closed,false),
            },
            // (a sharp join along a face left open is the opening's to cut off)
            Join::Sharp if !both => continue,
            Join::Sharp => kite(b,&crease,c,e.t,side,d),
        }.map_err(|m| m.saying(|m| format!("{what}: {m}")))?;
        out.push((By::Edge(EdgeId::new(ei)),(what,made)));
    }
    // the corners
    let face_at = faces_at(b);
    for (vi,vertex) in b.vertices().iter().enumerate() {
        let v = VertexId::new(vi);
        let Some(fs) = face_at.get(&v) else { continue };
        if !fs.iter().any(|&f| faces[f]) || done.contains(&v) { continue }
        let creases = at.get(&v).map(Vec::as_slice).unwrap_or(&[]);
        // a crease turning the other way: the points near the corner are nearer it or its faces
        if creases.iter().any(|c| !c.1) { continue }
        // two creases running on one into the other: their tubes' ends meet there, no corner
        let straight = creases.len() == 2 && dot(creases[0].0,creases[1].0) < -1.+1e-9;
        let needed = match of {
            Of::Sheet => creases.len() >= 2 && !straight,
            Of::Solid => if creases.is_empty() { !smooth_at(b,fs,v) } else { !straight },
        };
        if !needed { continue }
        let p = vertex.p;
        let what = format!("the corner at {p:?}");
        let joined: Vec<usize> = creases.iter().flat_map(|c| c.2).collect::<BTreeSet<usize>>().into_iter().collect();
        let piece = match join {
            Join::Round if of == Of::Solid => corner_ball(b,fs,p,side.sign(),d),
            Join::Round => ball_sector(b,&joined,p,side,d),
            Join::Sharp if !joined.iter().all(|&f| faces[f]) => continue,
            Join::Sharp => corner(b,&joined,p,side,d),
        }.map_err(|m| m.saying(|m| format!("{what}: {m}")))?;
        out.push((By::Corner(v),(what,piece)));
    }
    Ok(out)
}

/// Whether the faces `fs` at vertex `v` have one normal there: read just inside each face from
/// every use of an edge ending at `v` (along a pole's edge too), so a sphere's pole is smooth and a
/// cone's apex is not.
fn smooth_at(b: &Brep,fs: &BTreeSet<usize>,v: VertexId) -> bool {
    let mut normals: Vec<V> = Vec::new();
    for &fi in fs {
        let f = &b.faces()[fi];
        let (runs,[lo,hi]) = samples(b,f);
        let centre = [(lo[0]+hi[0])/2.,(lo[1]+hi[1])/2.];
        for (edge,run) in runs {
            let e = &b[edge];
            let near = run.iter().enumerate().filter(|&(k,_)| matches!(e.curve,EdgeCurve::Degenerate) && e.v[0] == v
                || k == 0 && e.v[0] == v || k == 8 && e.v[1] == v);
            for (_,uv) in near {
                let q = [uv[0]+1e-7*(centre[0]-uv[0]),uv[1]+1e-7*(centre[1]-uv[1])];
                let Some(n) = f.surface.normal(q) else { return false };
                normals.push(if f.reversed { scale(n,-1.) } else { n });
            }
        }
    }
    normals.iter().all(|&n| dot(n,normals[0]) > 1.-1e-8)
}

/// A profile of `loops` about `origin` square to `normal`, its edges unnamed.
fn profile(origin: V,normal: V,loops: Vec<Vec<ProfileEdge>>) -> Profile { Profile {origin,normal,loops,names:Vec::new()} }

/// The closed polygon through `c` as a loop of lines, its sides shorter than `tol` dropped.
fn polygon(c: &[V],tol: f64) -> Vec<ProfileEdge> {
    let n = c.len();
    (0..n).filter(|&k| distance(c[k],c[(k+1)%n]) > tol).map(|k| ProfileEdge::Line {a:c[k],b:c[(k+1)%n]}).collect()
}

/// **How near closing a feature an offset builds may come and be closed**, in the solid's
/// tolerances: twice the reach within which the Booleans take a point to be on a curve
/// (`tolerant::ON_CURVE`), so a hole no wider than that across — the eye of a torus all but as
/// wide as its circle, the shaft a bore's wall leaves swept all but to its axis — whose two sides
/// the Booleans cannot tell apart, is not built: a bore's rim grown by its radius to a part in 10⁹
/// left a torus with an eye a tolerance and a half wide, and a cylinder of that radius down the
/// bore, which the Booleans refused as "a torus's pieces end nowhere".  What is closed is
/// smaller than anything they would read apart, and its measures under a part in 10⁷ of the
/// solid's.
const CLOSED: f64 = 2.*super::tolerant::ON_CURVE;

/// The tube of radius `d` about the stretch `t` of the curve `c`, its ends flat (square to the
/// curve): a cylinder about a line, a torus's stretch about a circle (cut at the axis where it is
/// wider than the circle).  A cylinder's seam runs along the way `seam` turns from the line where
/// one is given (square to it, else as `disc` frames it): an edge's tube is seamed into the
/// material its faces' normals turn from, clear of the rulings where its moved faces touch it.
/// Framed as a disc is, square to a drafted edge, the seam stood a thousandth of a radian off a
/// face's normal, within the tolerance of the moved face all along it, and the Booleans laid the
/// two as touching where they are tangent (#1065).
fn tube(c: &Curve,t: [f64;2],d: f64,seam: Option<V>,tol: f64) -> Result<Brep,Tubeless> {
    match *c {
        Curve::Line {..} => {
            let (a,z) = (c.point(t[0]),c.point(t[1]));
            let axis = unit(sub(z,a));
            let section = match seam.map(|s| sub(s,scale(axis,dot(s,axis)))).filter(|s| norm(*s) > 1e-6) {
                Some(x) => profile(a,axis,vec![vec![ProfileEdge::Arc {frame:Frame::new(a,axis,x),r:d,span:None}]]),
                None => disc(a,axis,d),
            };
            prism(&section,0.,distance(a,z)).map_err(Tubeless::Not)
        }
        Curve::Circle(f,r) => {
            // **a tube all but as wide as its circle, its eye narrower than `CLOSED` tolerances, is
            // a horn torus**: its circle drawn in to the tube's radius, so the torus closes
            // on the axis exactly — a ring torus whose eye is a hair across (a bore's rim grown by
            // its radius to a part in 10¹⁰) was written as one, and a file's reader followed its
            // loop round that hair. (A tube a hair wider than its circle keeps it: a spindle's
            // lemon is no hair, its points on the axis the square root of the excess apart, and
            // its circle drawn out would lift the ring where it touches a face moved off the
            // circle's other face — a rim's torus touching the top's sweep at the bore's edge —
            // into the middle of that face)
            let r = if d < r && r-d <= CLOSED*tol { d } else { r };
            let e = add(scale(f.x,t[0].dcos()),scale(f.y,t[0].dsin()));
            let centre = add(f.o,scale(e,r));
            let n = cross(f.z,e);
            let plane = Frame::new(centre,n,e);
            // the disc clear of the axis: where it reaches past it, the arc on its side of it, shut
            // along the axis
            let c0 = (-r/d).clamp(-1.,1.).dacos();
            let loops = if d < r-tol {
                vec![vec![ProfileEdge::Arc {frame:plane,r:d,span:None}]]
            } else {
                // as wide as the circle (a horn torus), the disc touches the axis at one point:
                // the arc closes there, its ends on the axis as a sphere's meridian's are
                let at = |a: f64| plane.at([d*a.dcos(),d*a.dsin(),0.]);
                let mut l = vec![ProfileEdge::Arc {frame:plane,r:d,span:Some([-c0,c0])}];
                if distance(at(c0),at(-c0)) > tol { l.push(ProfileEdge::Line {a:at(c0),b:at(-c0)}); }
                vec![l]
            };
            revolve(&profile(centre,n,loops),f.o,f.z,(t[1]-t[0]).min(TAU)).map_err(Tubeless::Not)
        }
        _ => swept_tube(c,t,d),
    }
}

/// Why a tube about a curve is not built: it would fold where the curve turns tighter than its
/// radius (a crease's sector, clear of the fold, may join it instead), or anything else.
enum Tubeless { Folds(KernelError),Not(KernelError) }

impl From<Tubeless> for KernelError {
    fn from(t: Tubeless) -> KernelError { match t { Tubeless::Folds(why) | Tubeless::Not(why) => why } }
}

/// A path that steps along the curve `curve`: at `t` the translation from `start` to its point at
/// `t`, at its speed there. What carries a ball's centre along an edge.
#[derive(Debug)]
struct Stepped { curve: Curve,start: V }

impl Path for Stepped {
    fn at(&self,t: f64) -> Result<Motion,crate::KernelError> {
        let (p,d) = self.curve.d1(t);
        Motion::translation(sub(p,self.start),d)
            .map_err(|e| crate::KernelError::new(crate::Kind::Failed,format!("the curve at {t}: {e:?}")))
    }
}

/// **The tube of radius `d` about the stretch `t` of a curve no closed form carries a tube along**,
/// its ends flat: the ball of radius `d` carried along it (`canal::tube`, the one tube a
/// ball sweeps along any path), its wall the face family of its disc square to the curve, held
/// within the family's `EXACT` of its diameter. A closed curve's closes on itself with no end
/// (`canal::ring`, `family::ring`), so each face's moved copy of the curve lies along its wall
/// whole. Refused, by the tube's rows, where the curve turns tighter than `d` or comes back within
/// `2 d` of itself (the tube would fold or cross itself), and where it closes at a corner.
fn swept_tube(c: &Curve,t: [f64;2],d: f64) -> Result<Brep,Tubeless> {
    let (k,start) = (c.kind(),c.point(t[0]));
    let closed = distance(start,c.point(t[1])) <= tolerance(norm(start)+d);
    if closed && dot(unit(c.tangent(t[0])),unit(c.tangent(t[1]))) < 1.-1e-9 {
        return Err(Tubeless::Not(KernelError::failed(format!("the {k} closes on itself at a corner at {start:?}: no ball's tube runs round \
            it smoothly")).at(Witness::Point(start))))
    }
    let path = Trajectory::General(Arc::new(Stepped {curve:c.clone(),start}));
    let walls = if closed { canal::ring(&path,start,d,"",t) } else {
        canal::tube(&path,start,d,"",t).map(|tube| tube.and_then(|tube| match tube.spine { Spine::Tube(f) => Some(f),_ => None }))
    };
    let why = match walls {
        Ok(Some(f)) => return family_solid(&f,closed).map_err(Tubeless::Not),
        // the ball's own, where the centre never moves: an edge of no length
        Ok(None) => return Err(Tubeless::Not(KernelError::failed(format!("the {k} has no length to carry the ball along")))),
        Err(why) => why,
    };
    Err(match why {
        canal::Why::Refused(r) => {
            let at = Witness::Point(r.witness);
            match r.seen {
                canal::Seen::Turns {radius,..} => Tubeless::Folds(KernelError::failed(format!("the {k} turns on a radius of {radius} at \
                    {:?}, tighter than the tube's {d}: the tube would fold",r.witness)).at(at)),
                canal::Seen::Stops {..} => Tubeless::Not(KernelError::failed(format!("the {k} stops at {:?}, where it has no tangent",
                    r.witness)).at(at)),
                canal::Seen::Returns {distance,..} => Tubeless::Not(KernelError::failed(format!("the {k} comes back within {distance} of \
                    itself near {:?}, closer than the tube's diameter {}: the tube would cross itself",r.witness,2.*d)).at(at)),
            }
        }
        canal::Why::Path(e) => {
            let said = format!("the ball's tube along the {k} is not built: Path({e:?})");
            Tubeless::Not(e.saying(|_| said))
        }
        other => Tubeless::Not(KernelError::failed(format!("the ball's tube along the {k} is not built: {other:?}"))),
    })
}

/// The wedge of the tube of radius `d` about the stretch `t` of the curve `c` between the
/// directions `n` (each square to the curve at its start), the round between two faces moved
/// along them: a sector's prism along a line, turned about a circle.
fn wedge(c: &Curve,t: [f64;2],d: f64,n: [V;2]) -> Result<Brep,KernelError> {
    let a = c.point(t[0]);
    // the sector turns from `n[0]` to `n[1]` about the side `n[0] × n[1]` points along
    let axis = unit(cross(n[0],n[1]));
    let angle = dot(n[0],n[1]).clamp(-1.,1.).dacos();
    if !(angle > 1e-9) { return Err(KernelError::failed("its faces' normals are one: nothing to join")) }
    let far = add(a,scale(n[1],d));
    let sector = profile(a,axis,vec![vec![ProfileEdge::Line {a,b:add(a,scale(n[0],d))},
        ProfileEdge::Arc {frame:Frame::new(a,axis,n[0]),r:d,span:Some([0.,angle])},ProfileEdge::Line {a:far,b:a}]]);
    match *c {
        Curve::Line {..} => {
            // swept along the sector's own normal (its arc's frame's), forward or back along the edge
            let len = distance(a,c.point(t[1]));
            let (from,to) = if dot(axis,c.tangent(t[0])) > 0. { (0.,len) } else { (-len,0.) };
            prism(&sector,from,to)
        }
        Curve::Circle(f,_) => revolve(&sector,f.o,f.z,(t[1]-t[0]).min(TAU)),
        _ => Err(KernelError::failed(format!("no round is built along a {} yet: lines and circles are",c.kind()))),
    }
}

/// **The sector of the tube of radius `d` about the stretch `t` of the crease `c` between the faces
/// `faces`**, moved to `side`: at each point of the curve the arc of the ball's disc square to it
/// from the first face's normal round to the second's — every point nearest the crease stands in
/// it, the sector a ball rolled along the crease between the two moved faces sweeps — and, where
/// `widen` says, past each normal on into the face's own sweep (by an eighth of a turn, or as far as
/// keeps it clear of the fold), and its apex stood back from the crease into the solid (a quarter
/// of `d`, or as far as keeps it clear), so it overlaps its neighbours and holds the crease within
/// it, as the tube does, rather than meeting them face to face along it.  The disc is convex, so
/// the hull of any arc of it and any point of it lies within `d` of the crease, and the sector
/// widened is no less exact.  A face family (`family::family`) of the section's walls: its two radii and its arc, the
/// arc's numbers moving with the faces' normals (`Run::Round`), held within the family's `EXACT`
/// of its diameter.  Where the full tube would fold — the curve turning tighter than `d` — the
/// fold lies toward the curve's centre of curvature, and the sector, standing on the faces'
/// outward side, clear of it; refused where it is not (the arc would fold too).  A closed crease's
/// closes on itself with no end (`family::ring`), as its tube does, so each face's moved copy of
/// the crease lies along its arc's wall whole.
fn sectors(b: &Brep,faces: [usize;2],side: Side,c: &Curve,t: [f64;2],d: f64,closed: bool,widen: bool) -> Result<Brep,KernelError> {
    use crate::family::Run;
    if !(t[1] > t[0]) { return Err(KernelError::failed("the crease has no length")) }
    let turn = { let mid = 0.5*(t[0]+t[1]); let (_,[a,z]) = crease_at(b,faces,side,c,mid)?; dot(cross(a,z),c.tangent(mid)).signum() };
    // the arc at `s`: its point, the first normal and its quarter turn on about the tangent (the
    // way that turns it to the second), and the angle between the normals
    let arc = |s: f64| -> Result<(V,V,V,f64),KernelError> {
        let (p,[n0,n1]) = crease_at(b,faces,side,c,s)?;
        let axis = scale(unit(c.tangent(s)),turn);
        let angle = dot(cross(n0,n1),axis).datan2(dot(n0,n1));
        if !(angle > 1e-9 && angle < PI-1e-9) { return Err(KernelError::failed(format!("its faces' normals do not part at {p:?}"))) }
        Ok((p,n0,cross(axis,n0),angle))
    };
    // at points along the crease, the arc and the curvature vector, read once for every widening
    let steps = 256;
    let read = (0..=steps).map(|k| {
        let s = t[0]+(t[1]-t[0])*k as f64/steps as f64;
        let (_,v,acc) = c.d2(s);
        let vv = dot(v,v);
        if !(vv > 0.) { return Err(KernelError::failed(format!("it stops at {:?}, where it has no tangent",c.point(s)))) }
        Ok((arc(s)?,scale(sub(acc,scale(v,dot(acc,v)/vv)),1./vv)))
    }).collect::<Result<Vec<_>,KernelError>>()?;
    // how far the section's farthest point (on the arc widened by `m` each way, or the apex `back`
    // behind the crease along the arc's middle) reaches toward the centre of curvature, as a part of
    // the fold's distance there: the fold where it reaches 1
    let bend = |m: f64,back: f64| -> f64 {
        read.iter().map(|&((_,n0,y,angle),kappa)| {
            let (a,e) = (dot(n0,kappa),dot(y,kappa));
            // `a cos θ + e sin θ` over θ in [−m, angle + m]: its ends, and its top where that falls within
            let at = |th: f64| { let (sn,cs) = th.dsin_cos(); a*cs+e*sn };
            let top = e.datan2(a);
            let inside = (-m..=angle+m).contains(&top) || (-m..=angle+m).contains(&(top+TAU));
            let most = at(-m).max(at(angle+m)).max(if inside { a.dhypot(e) } else { f64::NEG_INFINITY });
            (d*most).max(-back*at(0.5*angle))
        }).fold(f64::NEG_INFINITY,f64::max)
    };
    let candidates: Vec<(f64,f64)> = if widen {
        [FRAC_PI_2/2.,FRAC_PI_2/4.,FRAC_PI_2/8.].into_iter().flat_map(|m| [d/4.,d/8.,d/16.].map(|k| (m,k))).collect()
    } else { Vec::new() };
    let (m,back) = candidates.into_iter().find(|&(m,k)| bend(m,k) <= 0.5).unwrap_or((0.,0.));
    let worst = bend(m,back);
    if !(worst < 1.-1e-6) { return Err(KernelError::failed(format!("its arc between its faces' normals reaches {worst} of the way to where it folds"))) }
    let section = |s: f64| -> Result<Vec<Vec<f64>>,KernelError> {
        let (p,n0,y,angle) = arc(s)?;
        let along = |th: f64| { let (sn,cs) = th.dsin_cos(); add(scale(n0,cs),scale(y,sn)) };
        let (u0,y0) = (along(-m),along(FRAC_PI_2-m));
        let (a,z) = (add(p,scale(u0,d)),add(p,scale(along(angle+m),d)));
        let apex = sub(p,scale(along(0.5*angle),back));
        Ok(vec![[apex,a].concat(),[p.as_slice(),&scale(u0,d),&scale(y0,d),&[angle+2.*m]].concat(),[z,apex].concat()])
    };
    let f = fitted(&section,vec![Run::Line,Run::Round,Run::Line],t,d,closed)?;
    family_solid(&f,closed)
}

/// The point at `s` of the crease `c` between the faces `faces` of `b`, and their outward normals
/// there turned to `side`.
fn crease_at(b: &Brep,faces: [usize;2],side: Side,c: &Curve,s: f64) -> Result<(V,[V;2]),KernelError> {
    let p = c.point(s);
    Ok((p,[outward(b,faces[0],p)?,outward(b,faces[1],p)?].map(|n| scale(n,side.sign()))))
}

/// **A section's face family fitted over the interval `span`**: the section's walls (of the kinds
/// `runs`, in walk order, as `section` gives their numbers) at the six Gauss–Lobatto stations of
/// each piece, the pieces halved until the numbers read between their nodes agree with the
/// section's within the family's `EXACT` of the size `d` (a plain number, an arc's sweep, counted
/// as so much of `d`).  Where the section comes back to itself (`closed`), the last station is the
/// first, to the bit.
fn fitted(section: &dyn Fn(f64) -> Result<Vec<Vec<f64>>,KernelError>,runs: Vec<crate::family::Run>,[from,to]: [f64;2],d: f64,closed: bool)
    -> Result<crate::build::family::Family,KernelError> {
    use crate::family::{EXACT,LONGEST_PIECE,NODES,weights};
    use crate::build::family::{Family,FamilyWall};
    const CHECKED_AT: [f64;3] = [0.06,0.5,0.94];
    let span = to-from;
    let tol = EXACT*2.*d;
    let first = section(from)?;
    let lens: Vec<usize> = first.iter().map(Vec::len).collect();
    let mut here = first.concat();
    if lens.len() != runs.len() { return Err(KernelError::failed("a section's walls and their kinds differ in number")) }
    // which numbers are plain (counted as so much of `d`): each wall's after its points and directions
    let plain: Vec<bool> = runs.iter().zip(&lens).flat_map(|(run,&len)| {
        let (p,dirs,_) = run.shape(len);
        (0..len).map(move |j| j >= 3*(p+dirs))
    }).collect();
    let (mut h,mut s) = (span/16.,from);
    let (mut spans,mut at,mut nodes): (Vec<[f64;2]>,Vec<[f64;6]>,Vec<Vec<f64>>) = (Vec::new(),Vec::new(),Vec::new());
    while to-s > span*1e-12 {
        if spans.len() >= 4096 { return Err(KernelError::failed(format!("its walls are not held within {tol} in 4096 pieces"))) }
        let end = if h >= to-s { to } else { s+h };
        let ss: [f64;6] = NODES.map(|x| s+(end-s)*(x+1.)/2.);
        let mut piece = vec![here.clone()];
        for &q in &ss[1..] { piece.push(section(q)?.concat()); }
        let mut miss = 0f64;
        for f in CHECKED_AT {
            let q = s+(end-s)*f;
            let w = weights(&ss,q);
            let want = section(q)?.concat();
            for j in 0..want.len() {
                let got: f64 = (0..6).map(|i| w[i]*piece[i][j]).sum();
                let scale = if plain[j] { d } else { 1. };
                miss = miss.max(scale*(got-want[j]).abs());
            }
        }
        // (the step grown or shrunk as the error of a degree-five fit goes, its sixth power)
        let grow = if miss > 0. { 0.9*(tol/miss).dpowf(1./6.) } else { 2. };
        if miss > tol && end-s > span*1e-9 { h = (end-s)*grow.clamp(0.1,0.5); continue }
        if miss > tol*1e3 { return Err(KernelError::failed(format!("its walls miss its section by {miss} between {s} and {end}"))) }
        h = ((end-s)*grow.clamp(0.5,2.)).min(span*LONGEST_PIECE);
        spans.push([s,end]);
        at.push(ss);
        (s,here) = (end,piece[5].clone());
        nodes.extend(piece);
    }
    if closed {
        let first = nodes[0].clone();
        if let Some(last) = nodes.last_mut() { *last = first; }
    }
    let mut offset = 0;
    let loops = vec![runs.into_iter().zip(&lens).map(|(run,&len)| {
        let wall = FamilyWall {name:String::new(),run,closed:false,nodes:nodes.iter().map(|n| n[offset..offset+len].to_vec()).collect()};
        offset += len;
        wall
    }).collect()];
    Ok(Family {spans,at,vanish:1e-6*d,loops,carry:None})
}

/// The sector of the ball of radius `d` about the corner `p` of the faces `faces` that their
/// normals (to `side`) span: the ball kept on the inner side of the plane through each two of
/// them.  Three faces only.
fn ball_sector(b: &Brep,faces: &[usize],p: V,side: Side,d: f64) -> Result<Brep,KernelError> {
    let ns = normals_to(b,faces,p,side,"round corner")?;
    let mut piece = sphere(p,ns.iter().fold([0.;3],|a,&n| add(a,n)),d)?;
    for k in 0..3 {
        let m = unit(cross(ns[k],ns[(k+1)%3]));
        piece = kept(&piece,p,if dot(m,ns[(k+2)%3]) < 0. { scale(m,-1.) } else { m },0.)?;
    }
    Ok(piece)
}

/// The prism of the kite between a line edge of two planes, its two copies moved `d` along each
/// plane's normal to `side`, and the line the moved planes meet in.
fn kite(b: &Brep,crease: &Crease,c: &Curve,t: [f64;2],side: Side,d: f64) -> Result<Brep,KernelError> {
    let Curve::Line {..} = c else { return Err(KernelError::failed(format!("no sharp join along a {} yet: a line between two planes is", c.kind()))) };
    if !crease.faces.iter().all(|&f| matches!(b.faces()[f].surface,Surface::Plane(_))) {
        return Err(KernelError::failed("no sharp join of curved faces yet: a line between two planes is"))
    }
    let [n1,n2] = crease.normals.map(|n| scale(n,side.sign()));
    let cos = dot(n1,n2);
    if !(1.+cos > 1e-9) { return Err(KernelError::failed("the faces fold back on one another: their moved planes never meet")) }
    let (a,z) = (c.point(t[0]),c.point(t[1]));
    let kite = polygon(&[a,add(a,scale(n1,d)),add(a,scale(add(n1,n2),d/(1.+cos))),add(a,scale(n2,d))],0.);
    prism(&profile(a,unit(sub(z,a)),vec![kite]),0.,distance(a,z))
}

/// The corner of the planar faces `faces` at `p` moved `d` to `side` and extended until they meet:
/// the parallelepiped every point of which stands between `0` and `d` from each face's plane to
/// that side — the slab of the first plane cut by the other two's.  Three planes only.
fn corner(b: &Brep,faces: &[usize],p: V,side: Side,d: f64) -> Result<Brep,KernelError> {
    if !faces.iter().all(|&f| matches!(b.faces()[f].surface,Surface::Plane(_))) {
        return Err(KernelError::failed("no sharp corner of curved faces yet: one of three planes is"))
    }
    let [n0,n1,n2] = normals_to(b,faces,p,side,"sharp corner")?;
    // the parallelepiped's far corner, where the three moved planes meet: its size
    let det = dot(n0,cross(n1,n2));
    if !(det.abs() > 1e-9) { return Err(KernelError::failed("its three planes meet in no point")) }
    let far = scale(add(add(cross(n1,n2),cross(n2,n0)),cross(n0,n1)),d/det);
    let reach = 2.*(norm(far)+d);
    let mut piece = prism(&square(p,n0,reach),0.,d)?;
    for n in [n1,n2] {
        piece = kept(&piece,p,n,0.)?;
        piece = kept(&piece,add(p,scale(n,d)),scale(n,-1.),0.)?;
    }
    Ok(piece)
}

/// **A face swept along its normal**: every `q + s n(q)` for `q` in face `fi` of `b`, `n` its
/// outward normal, `s` over `[s[0], s[1]]` — the solid between the face moved to `s[0]` and to
/// `s[1]` and the walls its boundary sweeps.  A plane's is the prism of its loops; a cylinder's,
/// a cone's, a sphere's or a torus's, bounded by its own parameter lines, the section between the
/// face's meridian and its moved copies turned through the face's span; an extrusion's so bounded
/// the face family of its line's rectangle (`extruded_sweep`); a turned curve's so bounded its
/// meridian's section turned (`turned_sweep`); any other face of those kinds, and a
/// spline sheet's, the face carried between its moved copies (`carried_sweep`).  Refused where the
/// sweep passes the surface's centre, or folds.
pub fn normal_sweep(b: &Brep,fi: usize,s: [f64;2]) -> Result<Brep,KernelError> { sound(own_sweep(b,fi,s)?) }

/// `normal_sweep`, not yet checked: a piece a Boolean takes.
fn own_sweep(b: &Brep,fi: usize,s: [f64;2]) -> Result<Brep,KernelError> {
    sweep(b,fi,s,Reach::default())?.ok_or_else(|| KernelError::failed(format!("{} is swept wholly past its axis",face_name(b,fi))))
}

/// How far a face's sweep reaches past the face itself: across each side of its box of
/// parameters (`[u0, u1, v0, v1]`) that borders a face left open, on to the end of its surface's
/// own range (a moved wall runs on until it meets the opening, which the solid then trims); and
/// whether the part past the surface's axis is cut away, as a distance set's piece may be (a point
/// past the axis is nearer the surface on the axis's far side, and not this face's); and whether
/// the face borders an opening at all, across which a face carried between its moved copies does
/// not run on yet; and the box of parameters swept where that is more than the face (`tubes`).
#[derive(Clone,Copy,Debug,Default)]
struct Reach { across: [bool;4],cut_at_axis: bool,opening: bool,over: Option<UvBox> }

/// The sweep `normal_sweep` builds, reaching as `reach` says; none where it is cut away wholly at
/// the axis.
fn sweep(b: &Brep,fi: usize,s: [f64;2],reach: Reach) -> Result<Option<Brep>,KernelError> {
    let f = &b.faces()[fi];
    let refuse = |why: KernelError| -> KernelError {
        let witness = f.loops.iter().flatten().next().map(|c| b[b[c.edge].v[0]].p);
        let why = why.saying(|why| format!("{} is not swept along its normal: {why} (at {witness:?})",face_name(b,fi))).of(About::Face(fi));
        match witness { Some(p) => why.at(Witness::Point(p)),None => why }
    };
    // where the face's loops are no profile's or its boundary not its own parameter lines, the face
    // carried between its moved copies
    let carried = |why: &str| if reach.opening { Err(KernelError::failed(format!("{why}, and it borders an opening"))) } else {
        carried_sweep(b,fi,s).map(Some).map_err(|m| m.saying(|m| format!("{why}, and carried between its moved copies, {m}")))
    };
    let built = match f.surface {
        Surface::Plane(fr) => {
            let normal = scale(fr.z,if f.reversed { -1. } else { 1. });
            match f.loops.iter().map(|l| plane_loop(b,l,normal)).collect::<Result<Vec<_>,_>>() {
                Ok(loops) => prism(&profile(fr.o,normal,loops),s[0],s[1]).map(Some),
                Err(why) => carried(&format!("its loops are no profile's: {why}")),
            }
        }
        Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => match reach.over.or_else(|| iso_box(b,f)) {
            Some(bx) => revolved_sweep(b,f,bx,s,reach),
            None => match past_centre(f,s,CLOSED*tolerance(b.size())) {
                Some(outer) if reach.cut_at_axis && !reach.opening => coned_sweep(b,fi,outer).map(Some),
                _ => carried("its boundary is not its own parameter lines"),
            },
        },
        Surface::Extrusion(..) if reach.opening || reach.across.contains(&true) =>
            Err(KernelError::failed("an extrusion's face bordering an opening is not swept yet")),
        // (a piece cut at the axis is a distance set's, which may reach back past the face)
        Surface::Extrusion(..) => match iso_box(b,f) {
            Some(bx) => extruded_sweep(b,fi,bx,s,reach.cut_at_axis).map(Some),
            None => carried("its boundary is not its own parameter lines"),
        },
        // a sheet's offset has no closed form, but is read exactly (`Surface::Offset`) over the
        // sheet's own parameters
        Surface::BSpline(..) | Surface::Offset(..) => carried("a sheet's offset has no closed form"),
        // a drafted curve's side: its offset is the draft moved on, over its own parameters
        Surface::Defined(..) if f.surface.has_normal_moved() => carried("it is a drafted curve's side"),
        // a curve turned: its meridian's section to its parallel turned, or, its boundary any other,
        // carried
        Surface::Revolution(..) if f.surface.has_normal_moved() => match iso_box(b,f) {
            Some(bx) if !reach.across.contains(&true) => turned_sweep(b,f,bx,s).map(Some),
            Some(_) => Err(KernelError::failed("a turned curve's face bordering an opening is not swept yet")),
            None => carried("its boundary is not its own parameter lines"),
        },
        _ => Err(KernelError::failed(format!("a {} has no offset in closed form",f.surface.kind()))),
    }.map_err(refuse)?;
    Ok(built.map(|swept| sourced(f,fi,swept)))
}

/// A piece swept from face `f` (`fi`) with what each of its faces came from, where its builder said
/// nothing: its ends the face moved, any other wall made by it.
fn sourced(f: &Face,fi: usize,mut swept: Brep) -> Brep {
    if swept.history().is_empty() {
        let src = FaceId::new(fi);
        let kind = f.surface.kind();
        let history: Vec<FaceSource> = swept.faces().iter().map(|sf| {
            if sf.name == "far" { FaceSource::Offset {face:src,reversed:true} }
            else if sf.name == "near" { FaceSource::Offset {face:src,reversed:false} }
            else if !matches!(f.surface,Surface::Plane(_)) && sf.surface.kind() == kind {
                FaceSource::Offset {face:src,reversed:sf.reversed != f.reversed}
            } else { FaceSource::Generated {parents:vec![src]} }
        }).collect();
        let mut ed = swept.edit();
        ed.set_history(history);
        swept = ed.finish();
    }
    swept
}

/// **An extrusion's face swept along its normal**: a curve `c(u)` swept along a line `z`,
/// `S(u, v) = c(u) + v z`, has its normal `n(u)` square to `z` and the same all along each line of
/// the sweep, so the face's points over a line `u` moved along it fill the rectangle between
/// `c(u) + v z` (`v` over the face's span) and its copy `s` off it along `n(u)` — four lines in the
/// plane of `z` and `n(u)`.  The sweep is the face family of that rectangle as `u` runs
/// (`family::family`; closed on itself, with no end, where the face runs round its curve,
/// `family::ring`), each wall a line run, held within the family's `EXACT` of its size; the face
/// moved is its wall at `s[1]`, exactly `c(u) + s n(u)` swept along `z` — the offset of a
/// spline or an ellipse, which has no closed form.  As a distance set's piece (`overlap`), the
/// rectangle reaches back past the face by a quarter of the distance (or less, clear of the fold)
/// into what the solid or the face's other sweep covers, so the face itself is no wall of it and
/// no Boolean meets the solid's face along it: every point within a distance less than `d` of a
/// point of the face is within `d` of the solid.  Where the rectangle's moved side would pass the
/// curve's centre of curvature (the sweep would fold), refused, or, as a distance set's piece, its
/// swallowtail trimmed (`trimmed`). A sweep the grid reads no fold of is held to have none by a
/// bound (`drafts::turned_back`), or refused.
fn extruded_sweep(b: &Brep,fi: usize,([u0,u1],[v0,v1]): ([f64;2],[f64;2]),s: [f64;2],overlap: bool) -> Result<Brep,KernelError> {
    let f = &b.faces()[fi];
    let Surface::Extrusion(frame,ref curve) = f.surface else { return Err(KernelError::failed("no extrusion")) };
    let mut e = Extruded {curve,frame,z:unit(frame.z),out:if f.reversed { -1. } else { 1. },v:[v0,v1],u:[u0,u1],closed:false};
    // the face closes round its curve where its two sides `u0`, `u1` are one line and its normal
    // is one there: a curve closed at a corner (its tangent turning at its ends) is swept open, each
    // end's section square to its own tangent, and the corner is a crease's
    e.closed = distance(f.surface.point([u0,v0]),f.surface.point([u1,v0])) <= tolerance(b.size())
        && e.normal(u0).ok().zip(e.normal(u1).ok()).is_some_and(|((_,a),(_,c))| norm(cross(a,c)) <= crate::util::part::PARALLEL && dot(a,c) > 0.);
    // the rate the sweep to `s` runs at `1 + s` of (`Extruded::rate`), on a grid of the curve,
    // and its least and most along it
    let rates = (0..=FOLD_GRID).map(|k| e.rate(e.at(k))).collect::<Result<Vec<f64>,_>>()?;
    let (lo,hi) = rates.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(lo,hi),&r| (lo.min(r),hi.max(r)));
    let unfolded = |[a,z]: [f64;2]| [a*lo,a*hi,z*lo,z*hi].into_iter().fold(f64::INFINITY,f64::min)+1.;
    // as a distance set's piece, reaching back past the face by a quarter of the distance, or less
    let deep = if s[0] == 0. { s[1] } else { s[0] };
    let backs = [4.,16.,64.].map(|k| -deep/k);
    let span = if overlap { backs.into_iter().map(|b| [deep.min(b),deep.max(b)]).find(|&x| unfolded(x) >= UNFOLDED).unwrap_or(s) } else { s };
    let least = unfolded(span);
    if least > 1e-6 {
        // held between the grid's places too (`drafts::turned_back`): a bend shorter than one of its
        // pieces, which the trimming below reads no fold of either
        for h in span {
            if let Ok(Some((t,r))) = crate::drafts::turned_back(&f.surface,[u0,u1],e.out*h) {
                return Err(KernelError::failed(format!("its sweep to {deep} folds where its curve turns tighter than that, at {:?} (its radius there {r})",f.surface.point([t,v0]))))
            }
        }
        return e.swept([u0,u1],span,e.closed)
    }
    let folds = || KernelError::failed(format!("its sweep to {deep} folds where its curve turns tighter than that (its rate across the fold {least})"));
    // a distance set's piece is the points within the distance, not the sweep: where the sweep
    // folds, its swallowtail trimmed, its back reaching past the face as far as the near side
    // unfolds all along it
    if !overlap { return Err(folds()) }
    let Some(back) = backs.into_iter().find(|&b| unfolded([b;2]) >= UNFOLDED) else { return Err(folds()) };
    trimmed(&e,&rates,[deep,back],tolerance(b.size())).map_err(|why| folds().saying(|f| format!("{f}, and its swallowtail is not trimmed: {}",why.msg)))
}

/// **How little the sweep along an extrusion's rectangle may stretch its area and be taken not to
/// fold**: a quarter, at the far side where it would (`trimmed`) and at the near side a distance
/// set's piece reaches back to (`extruded_sweep`).
const UNFOLDED: f64 = 0.25;

/// How many pieces of its curve an extrusion's face is read across for where its sweep folds.
const FOLD_GRID: usize = 512;

/// An extrusion's face read along its curve: the curve swept along `frame.z` (`z` its unit), which
/// way is out, its span of `v` and of `u`, and whether it closes round its curve.
struct Extruded<'a> { curve: &'a Curve,frame: Frame,z: V,out: f64,v: [f64;2],u: [f64;2],closed: bool }

impl Extruded<'_> {
    /// The parameter `k` of `FOLD_GRID` pieces along the face, `u` running on past `u1` round a
    /// closed curve.
    fn at(&self,k: usize) -> f64 { self.u[0]+(self.u[1]-self.u[0])*k as f64/FOLD_GRID as f64 }
    /// `u` taken round a closed curve, held to the face's span on an open one.
    fn wrap(&self,u: f64) -> f64 {
        let [u0,u1] = self.u;
        if self.closed { around(u,u0,u1-u0) } else { u.clamp(u0,u1) }
    }
    /// The curve's point at `v0`.
    fn point(&self,u: f64) -> V { add(self.curve.point(self.wrap(u)),scale(self.frame.z,self.v[0])) }
    /// The curve's point at `v0`, and its outward normal there.
    fn normal(&self,u: f64) -> Result<(V,V),KernelError> {
        let (p,du) = self.curve.d1(self.wrap(u));
        let n = cross(du,self.z);
        if !(norm(n) > 0.) { return Err(KernelError::failed(format!("its curve stops at {p:?}, where it has no normal"))) }
        Ok((add(p,scale(self.frame.z,self.v[0])),scale(unit(n),self.out)))
    }
    /// How fast the normal turns along the curve against the curve's own pace, `n' · c' / |c'|²`
    /// (`n = (c' × z) / |c' × z|`, so `n' · c' = (c'' × z) · c' / |c' × z|`): the sweep to `s`
    /// runs at `1 + s` that, and folds where it reaches nothing.
    fn rate(&self,u: f64) -> Result<f64,KernelError> {
        let z = self.z;
        let (p,du,ddu) = self.curve.d2(self.wrap(u));
        let w = norm(cross(du,z));
        if !(w > 0.) { return Err(KernelError::failed(format!("its curve stops at {p:?}, where it has no normal"))) }
        Ok(self.out*dot(cross(ddu,z),du)/(w*dot(du,du)))
    }
    /// The rectangle swept over `[a, z]` between the depths `span` along the normal: the face
    /// family of its four lines, closed on itself where it runs round the curve (`ring`).
    fn swept(&self,[a,z]: [f64;2],span: [f64;2],ring: bool) -> Result<Brep,KernelError> {
        let [v0,v1] = self.v;
        let section = |u: f64| -> Result<Vec<Vec<f64>>,KernelError> {
            let (p,n) = self.normal(u)?;
            let at = |v: f64,sd: f64| add(add(p,scale(self.frame.z,v-v0)),scale(n,sd));
            let c = [at(v0,span[0]),at(v1,span[0]),at(v1,span[1]),at(v0,span[1])];
            Ok((0..4).map(|k| [c[k],c[(k+1)%4]].concat()).collect())
        };
        let size = (v1-v0).abs().max(span[1]-span[0]);
        family_solid(&fitted(&section,vec![crate::family::Run::Line;4],[a,z],size,ring)?,ring)
    }
}

/// **An extrusion's face's distance set where its sweep folds: the swallowtail trimmed.**  Where
/// the curve turns tighter than the distance (its radius of curvature under it), the face's
/// rectangle swept to the distance folds, and its far side — the curve's offset — runs out to a
/// cusp, back across itself and out to another in a swallowtail.  But a point within the distance
/// of the face is nearest some point of it, and stands off it along the normal there by no more
/// than the curve's radius of curvature, before the centre of curvature: so the set is the
/// rectangles swept where the sweep does not fold, and, over each stretch where it does, whatever
/// holds the points nearest the stretch and nothing farther than the distance from the face.
///
/// So each stretch where the sweep would fold, with a margin (its area stretched by less than
/// `UNFOLDED` at the far side, read on the grid `rates`), is a **fold**, and the rectangles are
/// swept over the stretches between, unfolded, their ends square to the curve at the fold's ends.
/// Their far sides — the offset either side of the fold — run on into the fold until they cross,
/// and their union is trimmed there, where the offset crosses itself (an ellipse shrunk past
/// `b²/a`: a sharp edge up the long axis), as the union decides.  The fold's stretch is covered by
/// the prism of a **fan** (`fan`).  The curve lies square to its sweep (the prism's base is its
/// plane).  Refused where a fold reaches an end of a face that does not close round its curve.
/// `[deep, back]` are the distance and how far the rectangles reach back past the face.
fn trimmed(e: &Extruded,rates: &[f64],[deep,back]: [f64;2],tol: f64) -> Result<Brep,KernelError> {
    const N: usize = FOLD_GRID;
    let span = [deep.min(back),deep.max(back)];
    let period = e.u[1]-e.u[0];
    // the curve, sampled once: square to its sweep, and for every point's distance from it
    let samples: Vec<V> = (0..=4*N).map(|k| e.point(e.u[0]+period*k as f64/(4*N) as f64)).collect();
    if samples.iter().any(|&p| dot(sub(p,samples[0]),e.z).abs() > tol) { return Err(KernelError::failed("its curve does not lie square to its sweep")) }
    let bad: Vec<bool> = rates.iter().map(|r| 1.+deep*r < UNFOLDED).collect();
    // the folds, each its stretch's ends where the sweep is unfolded
    let first = if e.closed { (0..N).find(|&k| !bad[k]).ok_or_else(|| KernelError::failed("it folds all round its curve"))? } else { 0 };
    if !e.closed && (bad[0] || bad[N]) { return Err(KernelError::failed("it folds at an end of its face")) }
    // each fold from the last unfolded point before it to the first after, where `bad` flips
    let idx = |k: usize| if e.closed { k%N } else { k };
    let cuts: Vec<f64> = (first..if e.closed { first+N } else { N }).filter(|&k| bad[idx(k)] != bad[idx(k+1)])
        .map(|k| e.at(if bad[idx(k)] { k+1 } else { k })).collect();
    let folds: Vec<[f64;2]> = cuts.chunks(2).map(|c| [c[0],c[1]]).collect();
    let &end = cuts.last().ok_or_else(|| KernelError::failed("it does not fold"))?;
    // the stretches between, each the one before its fold (round a closed curve, the first the
    // last fold's end a turn back), and the one after the last on an open face
    let mut ends = vec![if e.closed { end-period } else { e.u[0] }];
    ends.extend(&cuts);
    if e.closed { ends.pop(); } else { ends.push(e.u[1]); }
    let stretches: Vec<[f64;2]> = ends.chunks(2).map(|c| [c[0],c[1]]).collect();
    let mut pieces: Vec<Piece> = Vec::new();
    for &[a,z] in &stretches { pieces.push((format!("its sweep over [{a}, {z}]"),e.swept([a,z],span,false)?)); }
    for (i,&fold) in folds.iter().enumerate() {
        let next = stretches[(i+1)%stretches.len()];
        let beside = [stretches[i][1]-stretches[i][0],next[1]-next[0]];
        let what = format!("its fold over [{}, {}]",fold[0],fold[1]);
        pieces.push((what.clone(),fan(e,fold,beside,[deep,back],&samples,tol).map_err(|m| m.saying(|m| format!("{what}: {m}")))?));
    }
    united(pieces,"no sweep")
}

/// **The fan over a fold** (`trimmed`, the fold `[ua, ub]`, the stretches swept beside it
/// `beside` long): the prism of a polygon from an apex a quarter of the way on from where the
/// normals at the fold's ends cross toward the distance `deep` (refused unless they cross within
/// it of both), into both sweeps beside it, out to points standing off the curve on its near side
/// twice the near span `back`, an eighth of the fold past its ends.  Two things are checked, each
/// refused by name: **every point of the fan is within the distance of the face** (each triangle of
/// apex and polygon side within the greater of its corners' distances from one point of the curve),
/// and **every point nearest the fold and within the distance of it lies in the fan** (a grid of
/// the fold and of the depths up to the distance or its radius of curvature, each point's distance
/// from the curve read from `samples` of it and refined about each sampled least).  The apex must
/// lie in both sweeps beside it, on a normal of each short of the distance.
fn fan(e: &Extruded,[ua,ub]: [f64;2],beside: [f64;2],[deep,back]: [f64;2],samples: &[V],tol: f64) -> Result<Brep,KernelError> {
    use crate::plane2 as p2;
    let ((pa,na),(pb,nb)) = (e.normal(ua)?,e.normal(ub)?);
    let plane = Frame::about(pa,e.z);
    let local = |p: V| { let l = plane.local(p); [l[0],l[1]] };
    // where the normals at its ends cross: `pa + sa na = pb + sb nb`
    let [sa,sb] = if norm(cross(na,nb)) > 1e-9 { crate::util::space::nearest_on_lines(pa,na,pb,nb) } else { [f64::NAN;2] };
    if !(sa*deep > 0. && sb*deep > 0. && sa.abs() < deep.abs() && sb.abs() < deep.abs()) {
        return Err(KernelError::failed(format!("the normals at its ends cross {sa} and {sb} off it, not within {deep}")))
    }
    // the apex, a quarter of the way on from there to the distance, between the sweeps beside
    let m = unit(scale(add(na,nb),deep.signum()));
    let apex = add(add(pa,scale(na,sa)),scale(m,(deep.abs()-sa.abs().max(sb.abs()))/4.));
    let tip = local(apex);
    // within the sweep beside from `from` over `along`: on the normal at some `u` of it, short of
    // the distance
    let inside_sweep = |from: f64,along: f64| -> Result<bool,KernelError> {
        let g = |u: f64| e.normal(u).map(|(p,n)| p2::cross([dot(n,plane.x),dot(n,plane.y)],p2::sub(tip,local(p))));
        let (mut prev,mut gp) = (from,g(from)?);
        for k in 1..=256 {
            let u = from+along*k as f64/256.;
            let gu = g(u)?;
            if (gu < 0.) != (gp < 0.) {
                let u = crate::util::roots::bracketed_root(|u| g(u).ok(),prev,gp,u,gu,1e-12*along.abs());
                let (p,n) = e.normal(u)?;
                let s = dot(sub(apex,p),n);
                return Ok(s*deep > 0. && s.abs() < deep.abs()*(1.-1e-3))
            }
            (prev,gp) = (u,gu);
        }
        Ok(false)
    };
    if !inside_sweep(ua,-beside[0])? || !inside_sweep(ub,beside[1])? { return Err(KernelError::failed(format!("its fan's apex {apex:?} lies in no sweep beside it"))) }
    // the polygon, an eighth of the fold past its ends
    let past = (ub-ua)/8.;
    if past > 0.5*beside[0] || past > 0.5*beside[1] { return Err(KernelError::failed("the sweeps beside it are shorter than it")) }
    const M: usize = 32;
    // the curve and the polygon at each of `M` pieces, and at each piece's middle
    let mut on = Vec::new();
    let mut ring = vec![apex];
    for j in 0..=2*M {
        let (p,n) = e.normal(ua-past+(ub-ua+2.*past)*j as f64/(2*M) as f64)?;
        on.push((p,n));
        if j%2 == 0 { ring.push(add(p,scale(n,2.*back))); }
    }
    let poly: Vec<[f64;2]> = ring.iter().map(|&q| local(q)).collect();
    // every triangle of the fan within the distance of a point of the curve, the fan simple (each
    // side turning the same way about the apex), and its polygon clear of the face
    let turn = |j: usize| p2::cross(p2::sub(poly[j+1],tip),p2::sub(poly[j+2],tip));
    let way = turn(0).signum();
    for j in 0..M {
        let (c,next,(mid,n)) = (on[2*j].0,on[2*j+2].0,on[2*j+1]);
        let far = distance(apex,c).max(2.*back.abs()+distance(c,next));
        if !(far < deep.abs()*(1.-1e-6)) { return Err(KernelError::failed(format!("its fan reaches {far} from the curve, past the distance"))) }
        if !(turn(j)*way > 0.) { return Err(KernelError::failed("its fan is not simple about its apex")) }
        if !(dot(sub(lerp(ring[j+1],ring[j+2],0.5),mid),n)*back.signum() > 1.25*back.abs()) { return Err(KernelError::failed("its fan's polygon dips back to the face")) }
    }
    // whether `q` is nearest the curve `s` off it: no sample nearer, nor any least about one —
    // refined only where it may dip that far between its samples, no farther than its longest
    // chord (and a hundredth) from them
    let (h,slack) = ((e.u[1]-e.u[0])/(samples.len()-1) as f64,1e-9*deep.abs());
    let chord = 1.01*samples.windows(2).map(|w| distance(w[0],w[1])).fold(0.,f64::max);
    let nearest = |q: V,s: f64| -> bool {
        let n = samples.len()-1;
        let d = |k: usize| distance(samples[k],q);
        let (mut l,mut here) = (if e.closed { d(n-1) } else { f64::INFINITY },d(0));
        for k in 0..=n {
            if here < s-slack { return false }
            let r = if k < n { d(k+1) } else if e.closed { d(1) } else { f64::INFINITY };
            if here <= l && here <= r && here-chord < s-slack {
                let at = e.u[0]+h*k as f64;
                let least = crate::util::roots::brent(&|u: f64| distance(e.point(u),q),at-h,at+h,1e-12*h,64,|_,_| false);
                if least.value < s-slack { return false }
            }
            (l,here) = (here,r);
        }
        true
    };
    for k in 0..=32 {
        let u = ua+(ub-ua)*k as f64/32.;
        let ((p,n),rate) = (e.normal(u)?,e.rate(u)?);
        let most = if rate*deep < 0. { deep.abs().min(1./rate.abs()) } else { deep.abs() };
        for j in 1..=16 {
            let s = most*j as f64/16.*(1.-1e-6);
            let q = add(p,scale(n,s*deep.signum()));
            if !p2::inside(&poly,local(q)) && nearest(q,s) { return Err(KernelError::failed(format!("{q:?}, nearest it, lies outside its fan"))) }
        }
    }
    prism(&profile(plane.o,e.z,vec![polygon(&ring,tol)]),0.,(e.v[1]-e.v[0])*norm(e.frame.z))
}

/// **A face swept along its normal by carrying it between its moved copies** (`normal_sweep`, any
/// boundary): the face moved to `h` lies on the surface moved along its normal with its
/// parameters kept (`Surface::normal_moved`, `S + h N` at each `(u, v)`), so its pcurves are its
/// own — the face on that surface, each edge the edge's curve carried along the normal at its
/// foot, its parameter kept (`moved_face`, `parallel::Parallel`) — and the wall an edge sweeps is
/// the ruled surface joining each of its points to its moved copies at `s[0]` and `s[1]`, the
/// normal there: exactly a `Blend` of the edge's two images at one parameter (a plane where they
/// lie in one). The rails between them are the normals at the face's vertices. So for a cone, a
/// torus, a spline swept along a line and a spline sheet alike.
///
/// **On a plane, a cylinder or a sphere the move is an affine map of space** `A_h`, linear in `h`
/// (a step, a stretch square to the axis, a scaling about the centre), carrying the surface onto
/// its moved one with its parameters kept, so there the face moved is the face's image under
/// `A_h` instead: its edges' images (`Curve::mapped`) are of the kernel's own kinds (an ellipse's
/// an ellipse), which the closed forms of the surface meetings and a file's exact curves take.
///
/// Refused where the surface keeps no parameters of its own as it moves (an ellipse swept along a
/// line, read over its rational spline's), where the move takes it past its centre or axis or a
/// cone's face reaches its apex (where it has no normal), or where the sweep folds (`unfolded`),
/// past the face's least radius of curvature.
fn carried_sweep(b: &Brep,fi: usize,s: [f64;2]) -> Result<Brep,KernelError> {
    let f = &b.faces()[fi];
    let out = if f.reversed { -1. } else { 1. };
    if !f.surface.has_normal_moved() {
        return Err(KernelError::failed(format!("its {}'s offset is read over no parameters of its own",f.surface.kind())))
    }
    let sheet = sheet_of(b,&[fi])?;
    let [s0,s1] = unfolded(b,f,[out*s[0],out*s[1]])?;
    // the face moved to `h`, onto `surface`: on its surface moved, an affine image where the move
    // is one
    let moved = |h: f64,surface: Surface| -> Result<Brep,KernelError> {
        let d = out*h;
        let map = match f.surface {
            Surface::Plane(fr) => Affine::new(Affine::IDENTITY.m,scale(fr.z,d)),
            Surface::Cylinder(fr,r) => Affine::stretch(&fr,[(r+d)/r,(r+d)/r,1.]),
            Surface::Sphere(fr,r) => Affine::stretch(&fr,[(r+d)/r;3]),
            _ => return Ok(moved_face(&sheet,surface,d)),
        }?;
        let mut c = sheet.mapped(&map).edit();
        // the moved surface's parameters are the face's own (an affine image's, wrapped, are too)
        c.set_face_surface(FaceId(0),surface);
        Ok(c.finish())
    };
    let (near,far) = (moved(s[0],s0)?,moved(s[1],s1)?);
    let tol = tolerance(b.size()+s[1]-s[0]);
    let (nv,ne) = (near.vertices().len() as u32,near.edges().len() as u32);
    let mut solid = near.clone().edit();
    solid.join(&far);
    // the face moved to `s[0]` bounds the sweep from the other side
    solid.flip_face(FaceId(0));
    // the normal at each vertex of the face, between its two copies, made where a wall uses it
    let mut rails: BTreeMap<VertexId,EdgeId> = BTreeMap::new();
    let mut rail = |solid: &mut crate::topo::Editor,v: VertexId| -> EdgeId {
        *rails.entry(v).or_insert_with(|| {
            let w = VertexId(v.raw()+nv);
            let (p,q) = (solid[v].p,solid[w].p);
            solid.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(sub(q,p))}),[0.,distance(p,q)],[v,w])
        })
    };
    let face = &near.faces()[0];
    let seams = face.seams();
    for c in face.loops.iter().flatten() {
        let (lo,hi) = (c.edge,EdgeId(c.edge.raw()+ne));
        let e = &near[lo];
        let EdgeCurve::Curve(a) = &e.curve else { continue };
        if seams.contains(&lo) { continue }
        let EdgeCurve::Curve(z) = &far[lo].curve else { unreachable!("an edge's image is a curve") };
        let tb = far[lo].t;
        let closed = e.v[0] == e.v[1];
        // out of the face across the edge where its walk is the face's: the walk's tangent across
        // the face's outward normal
        let mid = 0.5*(e.t[0]+e.t[1]);
        let p = a.point(mid);
        let walk = scale(a.tangent(mid),if c.reversed { -1. } else { 1. });
        let n = face.outward(p).ok_or_else(|| KernelError::failed(format!("no normal at {p:?} of its edge")))?;
        let away = cross(walk,n);
        let pts: Vec<V> = (0..=16).flat_map(|k| { let u = k as f64/16.; [a.point(e.t[0]+u*(e.t[1]-e.t[0])),z.point(tb[0]+u*(tb[1]-tb[0]))] }).collect();
        // the wall's surface, and its parameters at the edge's ends and their images (a plane's
        // read off it, a blend's the corners of its square), each use's pcurve between two of them
        let corners = [e.v[0],e.v[1],VertexId(e.v[0].raw()+nv),VertexId(e.v[1].raw()+nv)].map(|v| solid[v].p);
        let (surface,uv,pc): (Surface,[Uv;4],fn(Uv,Uv) -> Pcurve) = match flat(&pts,tol) {
            Some(plane) => (Surface::Plane(plane),corners.map(|q| { let l = plane.local(q); [l[0],l[1]] }),|a,b| Pcurve::Inverse {a,b}),
            None => {
                let blend = Blend::of(a.clone(),e.t,z.clone(),tb,Carry::Line {delta:[0.;3]},closed);
                (Surface::Defined(Frame::about(p,away),crate::geom::DefinedSurface::new(blend)),[[0.,0.],[1.,0.],[0.,1.],[1.,1.]],|a,b| Pcurve::Line {a,b})
            }
        };
        let used = |edge: EdgeId,reversed: bool,i: usize,j: usize| Coedge {edge,reversed,pcurve:pc(uv[i],uv[j])};
        let mut loops = if closed && matches!(surface,Surface::Plane(_)) {
            // an annulus: the edge and its image, each a loop of its own
            vec![vec![used(lo,false,0,1)],vec![used(hi,true,2,3)]]
        } else {
            let (r0,r1) = (rail(&mut solid,e.v[0]),rail(&mut solid,e.v[1]));
            vec![vec![used(lo,false,0,1),used(r1,false,1,3),used(hi,true,2,3),used(r0,true,0,2)]]
        };
        let reversed = dot(surface.normal_raw(surface.inverse(p)),away) < 0.;
        let wall = Face {surface,reversed,loops:vec![],name:FaceOrigin::empty()};
        // the outer loop counter-clockwise about the material's side, a hole's the other way
        let areas: Vec<f64> = loops.iter().map(|l| solid.loop_area(&wall,l)).collect();
        let outer = (0..loops.len()).max_by(|&i,&j| areas[i].abs().total_cmp(&areas[j].abs())).unwrap_or(0);
        for (k,l) in loops.iter_mut().enumerate() {
            if (areas[k] > 0.) == (reversed == (k == outer)) { *l = reverse_loop(std::mem::take(l)); }
        }
        loops.swap(0,outer);
        solid.face(Face {loops,..wall});
    }
    // every rail between two walls, or the face's boundary is not one the walls close
    let uses = solid.uses();
    if let Some((_,&r)) = rails.iter().find(|&(_,&r)| uses[r.index()].len() != 2) {
        return Err(KernelError::failed(format!("its walls do not close at the normal through {:?}",solid[solid[r].v[0]].p)))
    }
    let src = FaceId::new(fi);
    let mut history = vec![FaceSource::Offset {face:src,reversed:true},FaceSource::Offset {face:src,reversed:false}];
    history.resize(solid.faces().len(),FaceSource::Generated {parents:vec![src]});
    solid.set_history(history);
    Ok(solid.finish())
}

/// Where a sphere's face swept over `s` along its normal passes the sphere's centre, or comes within
/// `closed` of it: the radius of the sweep's other end, on the face's own side of it.
fn past_centre(f: &Face,s: [f64;2],closed: f64) -> Option<f64> {
    let Surface::Sphere(_,r) = f.surface else { return None };
    let [a,z] = s.map(|h| if f.reversed { r-h } else { r+h });
    (a.min(z) <= closed && a.max(z) > closed).then_some(a.max(z))
}

/// **A sphere's face swept to its centre** (`sweep`, a distance set's piece past it): the face
/// moved along its normal to the radius `outer`, scaled about the centre, and from each of its
/// edges the wall every radius of it lies in, down to the centre. Where the edge is an arc of a
/// great circle — a rounded corner's every one, each round ending square to its spine through the
/// ball's centre — the wall is a plane's sector; round any other circle it would be a cone standing
/// on its apex, which is refused.
fn coned_sweep(b: &Brep,fi: usize,outer: f64) -> Result<Brep,KernelError> {
    let f = &b.faces()[fi];
    let Surface::Sphere(fr,r) = f.surface else { unreachable!("a sphere's face is swept to its centre") };
    let c = fr.o;
    let mut sheet = sheet_of(b,&[fi])?;
    if outer != r {
        let mut ed = sheet.mapped(&Affine::stretch(&fr,[outer/r;3])?).edit();
        ed.set_face_surface(FaceId(0),Surface::Sphere(fr,outer));
        sheet = ed.finish();
    }
    let face = &sheet.faces()[0];
    let seams = face.seams();
    let tol = tolerance(b.size()+outer);
    let mut solid = sheet.clone().edit();
    // a hollow face's normal looks at the centre, into the sweep
    if f.reversed { solid.flip_face(FaceId(0)); }
    let mut centre = None;
    let mut spokes: BTreeMap<VertexId,EdgeId> = BTreeMap::new();
    for used in face.loops.iter().flatten() {
        let e = &sheet[used.edge];
        let EdgeCurve::Curve(a) = &e.curve else { continue };
        if seams.contains(&used.edge) { continue }
        let mid = a.point(0.5*(e.t[0]+e.t[1]));
        let walk = scale(a.tangent(0.5*(e.t[0]+e.t[1])),if used.reversed { -1. } else { 1. });
        // out of the face across the edge, square to its plane
        let away = unit(cross(walk,face.outward(mid).ok_or_else(|| KernelError::failed(format!("no normal at {mid:?} of its edge")))?));
        if (0..=16).any(|k| dot(sub(a.point(e.t[0]+(e.t[1]-e.t[0])*k as f64/16.),c),away).abs() > tol) {
            return Err(KernelError::failed(format!("it reaches past the centre of its sphere, and its edge through {mid:?} is no arc of a great circle")))
        }
        let plane = Frame::new(c,away,unit(sub(mid,c)));
        let uv = |p: V| { let [u,v,_] = plane.local(p); [u,v] };
        // the arc walked the other way than the face now walks it, then down to the centre and back
        let reversed = used.reversed == f.reversed;
        let [from,to] = if reversed { [e.v[1],e.v[0]] } else { e.v };
        let mut walls = vec![Coedge {edge:used.edge,reversed,pcurve:Pcurve::Inverse {a:uv(sheet[e.v[0]].p),b:uv(sheet[e.v[1]].p)}}];
        if from != to {
            let o = *centre.get_or_insert_with(|| solid.vertex(c));
            for (v,back) in [(to,false),(from,true)] {
                let p = sheet[v].p;
                let edge = *spokes.entry(v).or_insert_with(|| solid.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(sub(c,p))}),[0.,distance(p,c)],[v,o]));
                walls.push(Coedge {edge,reversed:back,pcurve:Pcurve::Line {a:uv(p),b:[0.;2]}});
            }
        }
        solid.face(Face {surface:Surface::Plane(plane),reversed:false,loops:vec![walls],name:FaceOrigin::empty()});
    }
    let uses = solid.uses();
    if spokes.values().any(|&e| uses[e.index()].len() != 2) { return Err(KernelError::failed("its walls do not close at the centre of its sphere")) }
    let src = FaceId::new(fi);
    let mut history = vec![FaceSource::Offset {face:src,reversed:f.reversed}];
    history.resize(solid.faces().len(),FaceSource::Generated {parents:vec![src]});
    solid.set_history(history);
    Ok(solid.finish())
}

/// **A face moved `d` along its normal** (`carried_sweep`; `sheet` the face alone, `under` its
/// surface moved, `Surface::normal_moved`): on `under`, so its pcurves are its own; each edge the
/// curve it lies on carried along the normal (`parallel::Parallel`; on a draft its end sections and
/// its rulings the moved draft's own, `drafts::Moved`), its parameter kept, its foot
/// read off the face's pcurve where that is a line or a curve of the parameters; and each vertex
/// the point it stands on carried so.
pub(crate) fn moved_face(sheet: &Brep,under: Surface,d: f64) -> Brep {
    use crate::parallel::{Foot,Parallel};
    if d == 0. { return sheet.clone() }
    let face = &sheet.faces()[0];
    let surface = &face.surface;
    // each edge's foot as the face's pcurve says, the first use's of a seam (either is the other a
    // period on)
    let mut feet: BTreeMap<EdgeId,Foot> = BTreeMap::new();
    for c in face.loops.iter().flatten() {
        let foot = match c.pcurve {
            Pcurve::Line {a,b} => Foot::Line {t:sheet[c.edge].t,a,b},
            Pcurve::Curve(ref k) => Foot::Curve(k.clone()),
            Pcurve::Inverse {..} => continue,
        };
        feet.entry(c.edge).or_insert(foot);
    }
    let mut c = sheet.clone().edit();
    let ground = crate::parallel::ground(surface);
    for vi in sheet.vertex_ids() {
        let p = sheet[vi].p;
        let uv = surface.continued_inverse(p);
        c.move_vertex(vi,add(p,sub(under.point(uv),ground.point(uv))));
    }
    let draft = crate::drafts::Moved::of(surface,&under);
    for (i,e) in sheet.edges().iter().enumerate() {
        let EdgeCurve::Curve(curve) = &e.curve else { continue };
        let ei = EdgeId::new(i);
        // (a draft's section moved is the moved draft's, and its ruling a line still)
        if let Some(own) = draft.as_ref().and_then(|m| m.cut(curve).or_else(|| m.edge(curve,e.t,feet.get(&ei)?))) { c.set_edge_curve(ei,EdgeCurve::Curve(own)); continue }
        let carried = Parallel::new(curve.clone(),surface.clone(),under.clone(),d,feet.remove(&ei));
        c.set_edge_curve(ei,EdgeCurve::Curve(carried.curve()));
    }
    c.set_face_surface(FaceId(0),under);
    c.finish()
}

/// **Where a face folds as it moves along its normal** (`carried_sweep`): the move `q ↦ q + h N(q)`
/// stretches the surface's area by `(1 − h κ₁)(1 − h κ₂)` at each point, `κ` its principal
/// curvatures toward the normal — `|P_u × P_v| / |S_u × S_v|` of the moved surface `P`
/// (`Surface::normal_moved`) read against the surface `S`, a quadratic in `h`, since `P`'s partials
/// are linear in it (Weingarten's) — and the sweep over `h` in `s` folds where it reaches nothing.
/// Read at three distances it is that quadratic exactly, its least over `s` at an end or its
/// vertex; read on a grid of each knot span of the box of the face's parameters (eight a span each
/// way, its sides among them) and of each stretch between where the curvature turns (a torus's `v`
/// at its outer and inner equators: a cone's curvature `cos α / ρ` runs one way along each
/// generator, a cylinder's, a sphere's and a plane's are constant), the face's own points and its
/// box's alike, so a fold is refused, naming where and how far, wherever the box holds one (at its
/// middle, where the curvature is the same everywhere); a curve's sweep along a line, and a draft
/// of one, by a bound over the whole of it (`drafts::turned_back`). A cone's face reaching its
/// apex, where it has no normal, is refused too, and a surface moved past its centre. The surface
/// moved to `s[0]` and to `s[1]`, read once.
fn unfolded(b: &Brep,f: &Face,s: [f64;2]) -> Result<[Surface;2],KernelError> {
    let (_,[lo,hi]) = samples(b,f);
    let base = &f.surface;
    if let Surface::Cone(_,r,a) = *base {
        let (sa,_) = a.dsin_cos();
        let least = (r+lo[1]*sa).min(r+hi[1]*sa);
        if !(least > tolerance(b.size())) { return Err(KernelError::failed("its face reaches its cone's apex, where it has no normal")) }
    }
    // a turned curve's face ending on the axis has a normal there only where it is the axis's own
    if let Surface::Revolution(fr,c) = base {
        for v in [lo[1],hi[1]] {
            let (p,d) = c.d1(v);
            if fr.local(p)[0].abs() <= tolerance(b.size()) && dot(unit(d),unit(fr.z)).abs() > 1e-9 {
                return Err(KernelError::failed("its face reaches its axis at a point where it has no normal"))
            }
        }
    }
    // (a cylinder or a sphere is alike all over: it folds at its centre and nowhere short of it)
    let closed = |m: &Surface| matches!(*m,Surface::Cylinder(_,r) | Surface::Sphere(_,r) if r <= CLOSED*tolerance(b.size()));
    let [Some(e0),Some(e1),Some(e2)] = [s[0],0.5*(s[0]+s[1]),s[1]].map(|h| base.normal_moved(h).filter(|m| !closed(m))) else {
        return Err(KernelError::failed(match base {
            Surface::Defined(..) => format!("its sweep over {s:?} folds: a section of the draft passes the centre of its curve's sharpest bend"),
            _ => format!("swept past the centre of its {}: no point stands that far off it",base.kind()),
        }))
    };
    // a curve's sweep along a line bends across it as the curve does, and is held whole
    // (`drafts::turned_back`), no bend between two places of a grid
    for h in s {
        if let Ok(Some((t,r))) = crate::drafts::turned_back(base,[lo[0],hi[0]],h) {
            return Err(KernelError::failed(format!("its sweep over {s:?} folds where the {} curves tighter than that, at {:?} (its curve's radius there {r})",
                base.kind(),base.point([t,lo[1]]))))
        }
    }
    let constant = matches!(base,Surface::Plane(_) | Surface::Cylinder(..) | Surface::Sphere(..));
    // where a torus's curvature across its tube, `cos v / (big + r cos v)`, turns
    let turns = |k: usize,[a,z]: [f64;2]| -> Vec<f64> {
        if k == 0 || !matches!(base,Surface::Torus(..)) { return vec![] }
        ((a/PI).ceil() as i64..=(z/PI).floor() as i64).map(|j| j as f64*PI).collect()
    };
    let grid = |k: usize| -> Vec<f64> {
        if constant { return vec![0.5*(lo[k]+hi[k])] }
        let mut cuts: Vec<f64> = std::iter::once(lo[k]).chain(base.breaks(k,[lo[k],hi[k]])).chain(turns(k,[lo[k],hi[k]])).chain([hi[k]]).collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let mut out = vec![lo[k]];
        for w in cuts.windows(2) { for j in 1..=8 { out.push(w[0]+(w[1]-w[0])*j as f64/8.); } }
        out
    };
    let (us,vs) = (grid(0),grid(1));
    for &u in &us { for &v in &vs {
        let (q,su,sv) = base.d1([u,v]);
        let n = cross(su,sv);
        let area = dot(n,n);
        if !(area > 1e-24*(dot(su,su)+dot(sv,sv)).dpowi(2)) { continue }
        // the stretch at each of the three distances, and the quadratic through them over `s`
        let [g0,g1,g2] = [&e0,&e1,&e2].map(|p| { let (_,pu,pv) = p.d1([u,v]); dot(cross(pu,pv),n)/area });
        let (a2,a1) = (2.*(g0-2.*g1+g2),-3.*g0+4.*g1-g2);
        let least = if a2 > 0. && (0. ..1.).contains(&(-a1/(2.*a2))) { g0-a1*a1/(4.*a2) } else { g0.min(g2) };
        if !(least > if constant { 0. } else { 1e-6 }) {
            return Err(KernelError::failed(format!("its sweep over {s:?} folds where the {} curves tighter than that, at {q:?} (its area stretched by {least:.3e} there)",base.kind())))
        }
    } }
    Ok([e0,e2])
}

/// A plane face's loop `l` as a profile's edges about `normal`: its lines, its arcs (each frame
/// turned to the normal) and its whole splines; a degenerate edge is passed over. What a plane face
/// is swept from (`sweep`), and what a tool's cap is read as one prism's profile from
/// (`swept::admission::Lone::read`).
pub(crate) fn plane_loop(b: &Brep,l: &[crate::topo::Coedge],normal: V) -> Result<Vec<ProfileEdge>,KernelError> {
    let mut edges = Vec::new();
    for c in l {
        let e = &b.edges()[c.edge.index()];
        let EdgeCurve::Curve(curve) = &e.curve else { continue };
        edges.push(match curve {
            Curve::Line {..} => ProfileEdge::Line {a:b.vertices()[e.v[0].index()].p,b:b.vertices()[e.v[1].index()].p},
            Curve::Circle(frame,r) => {
                // the arc's frame turned to the profile's normal: about the other way, its
                // parameter runs back
                let (frame,span) = if dot(frame.z,normal) < 0. {
                    (Frame {y:scale(frame.y,-1.),z:scale(frame.z,-1.),..*frame},[-e.t[1],-e.t[0]])
                } else { (*frame,e.t) };
                ProfileEdge::Arc {frame,r:*r,span:(e.t[1]-e.t[0] < TAU-1e-12).then_some(span)}
            }
            Curve::BSpline(sp) => {
                let [lo,hi] = sp.domain();
                if (e.t[0]-lo).abs() > 1e-12 || (e.t[1]-hi).abs() > 1e-12 { return Err(KernelError::failed("an edge on a stretch of its spline")) }
                ProfileEdge::Spline(sp.clone())
            }
            other => return Err(KernelError::failed(format!("an edge on a {}",other.kind()))),
        });
    }
    Ok(edges)
}

/// A cylinder's, cone's, sphere's or torus's face's sweep: its meridian's section between its
/// moved copies, turned through its span about the axis.
fn revolved_sweep(b: &Brep,f: &Face,([mut u0,u1],[mut v0,mut v1]): ([f64;2],[f64;2]),s: [f64;2],reach: Reach) -> Result<Option<Brep>,KernelError> {
    let fr = *f.surface.frame();
    let out = if f.reversed { -1. } else { 1. };
    let mut span = (u1-u0).min(TAU);
    // across a side bordering an opening: on to the end of the surface's range
    let [ul,uh,vl,vh] = reach.across;
    if ul || uh { u0 = 0.; span = TAU; }
    let long = 4.*b.size();
    match f.surface {
        Surface::Sphere(..) => { if vl { v0 = -FRAC_PI_2; } if vh { v1 = FRAC_PI_2; } }
        Surface::Torus(..) => if vl || vh { v1 = v0+TAU; },
        Surface::Cone(_,r,a) if a.dsin().abs() > 1e-12 => {
            // not past the apex
            let apex = -r/a.dsin();
            if vl { v0 = if apex < v0 { apex.max(v0-long) } else { v0-long }; }
            if vh { v1 = if apex > v1 { apex.min(v1+long) } else { v1+long }; }
        }
        _ => { if vl { v0 -= long; } if vh { v1 += long; } }
    }
    let e = add(scale(fr.x,u0.dcos()),scale(fr.y,u0.dsin()));
    let plane_normal = cross(fr.z,e);
    let at = |v: f64| f.surface.point([u0,v]);
    let n_at = |v: f64| f.surface.normal([u0,v]).map(|n| scale(n,out)).ok_or_else(|| KernelError::failed("no normal"));
    let tol = tolerance(b.size());
    let turned = |loops| revolve(&profile(fr.o,plane_normal,loops),fr.o,fr.z,span);
    let (centre,r) = match f.surface {
        Surface::Sphere(_,r) => (fr.o,r),
        Surface::Torus(_,big,r) => (add(fr.o,scale(e,big)),r),
        _ => {
            // a straight meridian: the section a quadrilateral
            let n = n_at(0.5*(v0+v1))?;
            let (p0,p1) = (at(v0),at(v1));
            // the section's distance from the axis, in its half-plane
            let rho = |q: V| dot(sub(q,fr.o),e);
            // (a corner within `CLOSED` tolerances of the axis is on it: a bore's wall swept by its
            // radius to within a part in 10⁸ left a shaft about the axis a tolerance wide, or a
            // section a hair past it, "a revolution's profile crosses its axis")
            let c = [add(p0,scale(n,s[0])),add(p1,scale(n,s[0])),add(p1,scale(n,s[1])),add(p0,scale(n,s[1]))]
                .map(|q| { let x = rho(q); if x.abs() <= CLOSED*tol { sub(q,scale(e,x)) } else { q } });
            if !c.iter().any(|&q| rho(q) < -tol) { return turned(vec![polygon(&c,tol)]).map(Some) }
            // past the axis the section stands on the far side of it: that part mirrored through
            // the axis, turned half a turn on, is the sweep's there, which a distance set's piece
            // leaves to the far side's faces
            let near = clipped(&c,&|q| rho(q));
            let near = if near.len() < 3 { None } else { Some(turned(vec![polygon(&near,tol)])?) };
            let past: Vec<V> = clipped(&c,&|q| -rho(q)).into_iter().map(|q| sub(q,scale(e,2.*rho(q)))).collect();
            if reach.cut_at_axis || past.len() < 3 { return Ok(near) }
            let far = turned(vec![polygon(&past,tol)])?.moved(&Rigid::turn(fr.o,fr.z,PI));
            return match near {
                None => Ok(Some(far)),
                Some(near) => Ok(Some(combined(&near,&far,Op::Union,0.)?)),
            }
        }
    };
    let vm = 0.5*(v0+v1);
    let k = dot(n_at(vm)?,sub(at(vm),centre)).signum();
    // past the centre of its section's circle (a torus's tube, a sphere's) the moved face turns
    // inside out; a point there is no nearer this face than the centre's distance (the focal
    // distance bounds a nearest point's), so a distance set's piece stops at the centre, and the
    // far side's faces own what lies beyond it (a concave round grown past its radius, a convex
    // one shrunk past it)
    let mut radii = [r+k*s[0],r+k*s[1]];
    if reach.cut_at_axis { radii = radii.map(|q| q.max(0.)); }
    if radii.iter().any(|&q| q < -tol) {
        return Err(KernelError::failed(format!("swept past the centre of its {}: no point stands that far off it",f.surface.kind())))
    }
    if v1-v0 >= TAU-1e-12 {
        // a whole tube's sweep: the tube of the far radius about its middle circle less the near
        // one's, each cut at the axis where it is wider than the circle
        let Surface::Torus(tf,big,_) = f.surface else { unreachable!() };
        let middle = Curve::Circle(tf,big);
        let (near,far) = (radii[0].min(radii[1]),radii[0].max(radii[1]));
        if far > big+tol && !reach.cut_at_axis { return Err(KernelError::failed("its sweep passes the axis of its torus")) }
        let outer = tube(&middle,[u0,u0+span],far,None,tol)?;
        if near <= tol { return Ok(Some(outer)) }
        return Ok(Some(combined(&outer,&tube(&middle,[u0,u0+span],near,None,tol)?,Op::Cut,0.)?))
    }
    // the section's frame turns about the profile's normal, `z × e`, so its `y` is the axis's
    // opposite: the surface's `v` is the arc's `−v`
    let frame = Frame::new(centre,plane_normal,e);
    let pt = |q: f64,v: f64| add(centre,add(scale(e,q*v.dcos()),scale(fr.z,q*v.dsin())));
    if matches!(f.surface,Surface::Torus(..)) && [v0,v1].iter().flat_map(|&v| radii.map(|q| pt(q,v)))
        .chain(radii.iter().map(|&q| sub(centre,scale(e,q)))).any(|q| dot(sub(q,fr.o),e) < -tol) {
        return Err(KernelError::failed("its sweep passes the axis of its torus"))
    }
    let mut l: Vec<ProfileEdge> = radii.iter().filter(|&&q| q > tol).map(|&q| ProfileEdge::Arc {frame,r:q,span:Some([-v1,-v0])}).collect();
    for v in [v0,v1] {
        let (a,z) = (pt(radii[0].max(0.),v),pt(radii[1].max(0.),v));
        if distance(a,z) > tol { l.push(ProfileEdge::Line {a,b:z}); }
    }
    turned(vec![l]).map(Some)
}

/// **A turned curve's face's sweep, bounded by its own parameter lines**: the section between its
/// meridian's parallels at `s[0]` and `s[1]` (`plane_parallel`) and the normals at its two ends,
/// turned through its span about the axis — its rims' walls cones and planes, its rims circles.
/// Refused where the meridian turns tighter than the sweep (`unfolded`) and where the section
/// reaches past the axis.
fn turned_sweep(b: &Brep,f: &Face,([u0,u1],[v0,v1]): ([f64;2],[f64;2]),s: [f64;2]) -> Result<Brep,KernelError> {
    let Surface::Revolution(fr,ref c) = f.surface else { return Err(KernelError::failed("no revolution")) };
    let out = if f.reversed { -1. } else { 1. };
    unfolded(b,f,[out*s[0],out*s[1]])?;
    let at_u0 = Rigid::turn(fr.o,fr.z,u0);
    // the meridian over the face's stretch, moved `h` out of the solid, in the half-plane at `u0`
    let moved = |h: f64| -> Result<(ProfileEdge,[V;2]),KernelError> {
        let none = || KernelError::failed("its meridian has no parallel over its span");
        let c = PlaneParallel::moved_by(c,scale(fr.y,-1.),out*h).ok_or_else(none)?;
        let whole = crate::geom::curve_domain(&c) == Some([v0,v1]);
        let c = match &c {
            _ if whole => c,
            Curve::BSpline(m) => Curve::BSpline(Arc::new(m.segment([v0,v1]))),
            Curve::Ellipse(g,a,e) => Curve::BSpline(Arc::new(crate::nurbs::ellipse_arc(g,*a,*e,[v0,v1]))),
            Curve::Defined(d) if let Some(p) = d.of::<PlaneParallel>() =>
                PlaneParallel::new(p.of.clone(),p.w,p.d,Some([v0,v1])).ok_or_else(none)?.curve(),
            _ => return Err(none()),
        }.moved(&at_u0);
        let [a,z] = crate::geom::curve_domain(&c).ok_or_else(none)?;
        let ends = [c.point(a),c.point(z)];
        Ok((match c { Curve::BSpline(m) => ProfileEdge::Spline(m),c => ProfileEdge::Exact(c) },ends))
    };
    let ((near,[p0,p1]),(far,[q0,q1])) = (moved(s[0])?,moved(s[1])?);
    let mut l = vec![near,far];
    // (a meridian closed on itself with no corner has no ends to join: its section is a ring)
    let tol = tolerance(b.size());
    let closed = distance(p0,p1) <= tol && distance(q0,q1) <= tol;
    if !closed { l.extend([(p0,q0),(p1,q1)].map(|(a,b)| ProfileEdge::Line {a,b})); }
    let loops = if closed {
        // the wider loop outside
        let size = |e: &ProfileEdge| match e { ProfileEdge::Spline(m) => crate::geom::diagonal(Curve::BSpline(m.clone()).bounds(m.domain())),
            ProfileEdge::Exact(c) => c.defined::<PlaneParallel>().map_or(0.,crate::geom::CurveDefinition::size),_ => 0. };
        l.sort_by(|a,b| size(b).total_cmp(&size(a)));
        l.into_iter().map(|e| vec![e]).collect()
    } else { vec![l] };
    let normal = cross(fr.z,at_u0.vector(fr.x));
    revolve(&profile(fr.o,normal,loops),fr.o,fr.z,(u1-u0).min(TAU))
}

/// The polygon `c` kept where `rho` is at least nothing (Sutherland–Hodgman against one line).
pub(crate) fn clipped(c: &[V],rho: &dyn Fn(V) -> f64) -> Vec<V> {
    let mut out = Vec::new();
    for k in 0..c.len() {
        let (p,q) = (c[k],c[(k+1)%c.len()]);
        let (a,z) = (rho(p),rho(q));
        if a >= 0. { out.push(p); }
        if (a < 0.) != (z < 0.) { out.push(lerp(p,q,a/(a-z))); }
    }
    out
}

/// Which sides of face `fi`'s box of parameters (`[u0, u1, v0, v1]`) its moved wall runs on across:
/// those that border faces `walled` does not mark all along, where the surface leads out through
/// the opening. A cylinder or a cone runs straight on along its axis. Round a turn — about the axis,
/// or round a torus's tube — the wall comes back, so it runs on only where the face's other side
/// borders an opening too, to meet itself: a round between an open top and a kept side, carried round,
/// would stand a whole pipe in the cavity. And a ball, or a turn, that leaves its face smoothly for
/// the open one turns back into the solid there. Where it does not run on, what lies past its
/// edge is its rim's (`rims`).
/// `over` is the box where the face is swept over more than itself (`tubes`).
fn open_sides(b: &Brep,uses: &[Vec<(usize,bool)>],fi: usize,walled: &[bool],over: Option<UvBox>) -> [bool;4] {
    let f = &b.faces()[fi];
    // whether a side is run on across along a turn, u's and v's
    let turns = match f.surface {
        Surface::Cylinder(..) | Surface::Cone(..) => [true,false],
        Surface::Sphere(..) | Surface::Torus(..) => [true,true],
        _ => return [false;4],
    };
    let Some(([u0,u1],[v0,v1])) = over.or_else(|| iso_box(b,f)) else { return [false;4] };
    let eps = 1e-9*(1.+u1.abs().max(v1.abs()));
    // each side: whether some edge runs along it, and whether every one that does leads out
    let (mut along,mut out) = ([false;4],[true;4]);
    for c in f.loops.iter().flatten() {
        let e = &b.edges()[c.edge.index()];
        if matches!(e.curve,EdgeCurve::Degenerate) { continue }
        let Some(g) = uses[c.edge.index()].iter().map(|u| u.0).find(|&g| g != fi) else { continue };
        let mid = c.pcurve.at(0.5*(e.t[0]+e.t[1]),e,&f.surface,b.vertices());
        for (k,(x,at)) in [(mid[0],u0),(mid[0],u1),(mid[1],v0),(mid[1],v1)].into_iter().enumerate() {
            if (x-at).abs() <= eps { along[k] = true; if walled[g] || turns[k/2] && smooth_across(b,c.edge.index(),fi,g) { out[k] = false; } }
        }
    }
    let mut on = [0,1,2,3].map(|k| along[k] && out[k]);
    let mut paired = |k: usize| if !(on[k] && on[k+1]) { on[k] = false; on[k+1] = false; };
    paired(0);
    if matches!(f.surface,Surface::Torus(..)) { paired(2); }
    on
}

/// Whether faces `f` and `g` run on smoothly into each other halfway along edge `e`: one outward
/// normal there.
fn smooth_across(b: &Brep,e: usize,f: usize,g: usize) -> bool {
    let p = super::sew::middle(b,e);
    matches!([b.faces()[f].outward(p),b.faces()[g].outward(p)],[Some(m),Some(n)] if norm(sub(m,n)) <= 1e-9)
}

/// The box of a face's parameters, where its loops run only along its own parameter lines and
/// round that box's sides: `([u0, u1], [v0, v1])`.
fn iso_box(b: &Brep,f: &Face) -> Option<([f64;2],[f64;2])> {
    let (runs,[lo,hi]) = samples(b,f);
    let eps = 1e-9*(1.+hi[0].abs().max(hi[1].abs()));
    for (_,run) in &runs {
        let along = (0..2).find(|&k| run.iter().all(|p| (p[k]-run[0][k]).abs() <= eps))?;
        let x = run[0][along];
        if (x-lo[along]).abs() > eps && (x-hi[along]).abs() > eps { return None }
    }
    Some(([lo[0],hi[0]],[lo[1],hi[1]]))
}

/// **The faces `faces` of `b` as a sheet**: those faces alone, with the edges and vertices they
/// use, bounding no solid — a face of a solid lifted out to be thickened.
pub fn sheet_of(b: &Brep,faces: &[usize]) -> Result<Brep,KernelError> {
    if let Some(&f) = faces.iter().find(|&&f| f >= b.faces().len()) { return Err(KernelError::failed(format!("no face {f} to lift out"))) }
    let ids: Vec<FaceId> = faces.iter().copied().map(FaceId::new).collect();
    Ok(b.sub(&ids))
}
