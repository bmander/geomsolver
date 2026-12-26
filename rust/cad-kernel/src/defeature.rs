//! **Faces deleted** (brep-bench's `edit/` cases; OCCT's `BRepAlgoAPI_Defeaturing` studied for
//! what is asked, not how): faces taken out of a solid and the gap they leave closed by the faces
//! round them, each run on along its own surface until they meet.
//!
//! **As a set.** The faces round the deleted ones — every face sharing an edge with one — are
//! each run on along its surface: a sheet of that surface over its own face and past it, as far as
//! the solid reaches and half as far again (`sheet`). The solid and those sheets part space into
//! cells (`boolean::arrangement`), each inside the solid or out. A **gap** is a bounded cell bounded
//! by nothing but pieces of deleted faces and of the sheets run on past their faces — no piece of a
//! face the solid keeps — and by at least one deleted face: what the deleted faces and the faces
//! round them, run on, close off. The result is every cell the solid holds, each gap turned over —
//! a gap the solid held (a round in a concave corner, a boss's root) given up, a gap outside it (a
//! round on a convex edge, a hole) taken in — and its boundary is the selection's
//! (`boolean::selection`). Nothing is classified by shape: a convex round and a concave one, a hole
//! and a boss, a bevel and a flat are each the gap their faces close, and the sheets' pieces
//! running on through the material or out into the air bound nothing kept and go.
//!
//! **The faces round them made whole.** A sheet is its face's own surface over a box of its own
//! parameters holding the face, so each of its pieces is a piece of that face and is joined to it
//! where they share an edge (the selection's healing, read for the sheet's pieces as for the face's
//! own): a top run on over a round's corner is one face again, a side run on across a notch one
//! rectangle. Faces round the deleted ones on one surface (a side a notch parted, a cone a groove
//! parted) share one sheet and are one face again where the gap joins them.
//!
//! **Refused** where nothing closes: a deleted face no gap holds — the faces round it, run on as
//! far as the sheets reach, do not meet past it — is named, as is a face round them whose surface
//! is not one this module runs on (a plane, a cylinder, a cone, a sphere, a torus). And where the
//! answer would be another solid: a piece of a face of the solid without the solid on one side of it
//! and not the other (`parted`), or a face nobody asked to delete gone whole. A gap has no piece of a
//! face further off than those round the deleted ones, so no such face is lost in part either.
use std::collections::{BTreeMap,BTreeSet};

use super::boolean::{arrangement,face_parameters,members,selection_by};
use super::complex::Complex;
use super::fillet::one_surface;
use super::geom::{Curve,Frame,Surface,Uv,V};
use super::topo::{reverse_loop,Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve,VertexId};
use super::KernelError;
use crate::util::fmath::Det;
use crate::util::space::{add,cross,dot,scale,segment_distance,sub,unit};
use std::f64::consts::{FRAC_PI_2,TAU};

/// **`solid` with `faces` deleted** (the module's account), to `tol`.
pub fn deleted(solid: &Brep,faces: &[usize],tol: f64) -> Result<Brep,KernelError> {
    let gone: BTreeSet<usize> = faces.iter().copied().collect();
    if gone.is_empty() { return Ok(solid.clone()) }
    if let Some(&f) = gone.iter().find(|&&f| f >= solid.faces().len()) {
        return Err(KernelError::failed(format!("there is no face {f} to delete: the solid has {}",solid.faces().len())))
    }
    if gone.len() == solid.faces().len() { return Err(KernelError::failed("deleting every face of a solid leaves nothing to close the gap")) }
    // the faces round the deleted ones: each sharing an edge with one
    let uses = solid.uses();
    let mut round: BTreeSet<usize> = BTreeSet::new();
    for u in uses {
        if !u.iter().any(|x| gone.contains(&x.face.index())) { continue }
        round.extend(u.iter().map(|x| x.face.index()).filter(|f| !gone.contains(f)));
    }
    if round.is_empty() { return Err(KernelError::failed("the faces deleted share no edge with a face kept: nothing runs on to close the gap")) }
    // one sheet for each surface they lie on, the faces on it its class
    let classes = surface_classes(solid,&round,tol);
    let sheets = run_on_sheets(solid,&classes,&reach(solid),"deleted")?;
    let mut operands: Vec<&Brep> = vec![solid];
    operands.extend(sheets.iter());
    let complex = arrangement(&operands,tol)?;
    let inside = members(&complex,&[solid],tol)?;
    let cells = complex.cells()?;
    parted(solid,&complex,&inside)?;
    // each face of the complex: a piece of a face kept, of one round the deleted ones, of a deleted
    // one, or of a sheet alone
    #[derive(Clone,Copy,PartialEq)]
    enum Piece { Kept,Round,Deleted(usize),Sheet }
    let piece: Vec<Piece> = complex.origins.iter().map(|o| {
        let own = || o.iter().filter(|o| o.operand == 0).map(|o| o.face);
        if own().any(|f| !gone.contains(&f) && !round.contains(&f)) { Piece::Kept }
        else if own().any(|f| round.contains(&f)) { Piece::Round }
        else { own().next().map_or(Piece::Sheet,Piece::Deleted) }
    }).collect();
    // a gap: bounded by a deleted face, a sheet run on, and nothing kept but faces round them (a fin,
    // a face with the cell on both sides, bounds nothing)
    let keep: Vec<bool> = (0..cells.len()).map(|c| {
        if c == 0 { return false }
        let sides = complex.cell_sides(cells,c);
        let bounding: Vec<Piece> = sides.iter().filter(|&&(f,front)| !sides.contains(&(f,!front))).map(|&(f,_)| piece[f]).collect();
        let gap = bounding.iter().any(|p| matches!(p,Piece::Deleted(_))) && bounding.contains(&Piece::Sheet) && !bounding.contains(&Piece::Kept);
        if crate::debug() { eprintln!("deleted: cell {c}, volume {}, inside {}, gap {gap}",cells[c].volume,inside[c][0]) }
        inside[c][0] != gap
    }).collect();
    // a deleted face left between a cell kept and one not is one no gap closed
    for (f,p) in piece.iter().enumerate() {
        let Piece::Deleted(o) = *p else { continue };
        let [a,b] = complex.sides(f)?;
        if keep[a] != keep[b] {
            return Err(KernelError::failed(format!("{} closes no gap: the faces round it, run on, do not meet past it",named(&solid.faces()[o]))))
        }
    }
    // nor a face nobody asked to delete given up whole: what the deleted faces and the faces round
    // them bound may be the solid itself, where the gap past them does not close
    let mut left: BTreeSet<usize> = BTreeSet::new();
    for (f,o) in complex.origins.iter().enumerate() {
        let [a,b] = complex.sides(f)?;
        if keep[a] != keep[b] { left.extend(o.iter().filter(|o| o.operand == 0).map(|o| o.face)); }
    }
    if let Some(f) = (0..solid.faces().len()).find(|f| !gone.contains(f) && !left.contains(f)) {
        return Err(KernelError::failed(format!("deleting {} takes {} with it, which was not to be deleted",
            gone.iter().map(|&g| named(&solid.faces()[g])).collect::<Vec<_>>().join(", "),named(&solid.faces()[f]))))
    }
    // each sheet's piece a piece of its class's first face, and each face of a class on that face's
    // own surface one with it
    let host_of = hosts(solid,&classes);
    let origin = |f: usize| match first(&complex,f) {
        (0,g) => (0,host_of.get(&g).copied().unwrap_or(g)),
        (k,_) => (0,classes[k-1][0]),
    };
    selected(&complex,&keep,&origin,tol,"faces deleted")
}

/// **Whether the arrangement parts space as `solid` does**, its operand 0, `inside` whether each
/// cell lies in it: every piece of a face of the solid has a cell in it on one side and one out of
/// it on the other. Where one has not — a surface run on, tangent to a face beside it, ordered on
/// the wrong side of it; a solid whose boundary crosses itself — a selection of its cells is a solid
/// nobody asked for though it checks as one, so it is refused, naming the face.
fn parted(solid: &Brep,complex: &Complex,inside: &[Vec<bool>]) -> Result<(),KernelError> {
    for (f,o) in complex.origins.iter().enumerate() {
        let Some(o) = o.iter().find(|o| o.operand == 0) else { continue };
        let [behind,front] = complex.sides(f)?;
        if (inside[behind][0],inside[front][0]) != (o.alike,!o.alike) {
            return Err(KernelError::failed(format!("the faces round the deleted ones, run on, are not parted from {} here: \
                the arrangement does not tell its two sides apart",named(&solid.faces()[o.face]))))
        }
    }
    Ok(())
}

/// **Edges run on are one edge**: a straight edge that ended at a deleted face, or at one drafted
/// out, and runs on past it is, in the selection, its old piece and a piece where its two faces run
/// on meet, the same line read twice and parted at a vertex no other edge reaches. The two are put
/// on one line, end to end in its parameter, and joined (`boolean::rejoined`).
pub(super) fn straightened(b: Brep,tol: f64) -> Brep {
    let mut ends: Vec<Vec<usize>> = vec![Vec::new();b.vertices().len()];
    for (i,e) in b.edges().iter().enumerate() { for v in e.v { ends[v.index()].push(i) } }
    // (an edge a face reads by a curve of its own parameters, as a file may hand over, is left as it is)
    let mut own: Vec<bool> = vec![false;b.edges().len()];
    for c in b.faces().iter().flat_map(|f| f.loops.iter().flatten()) { own[c.edge.index()] |= matches!(c.pcurve,Pcurve::Curve(_)); }
    let line = |e: usize| !own[e] && matches!(b.edges()[e].curve,EdgeCurve::Curve(Curve::Line {..}));
    // the line through a vertex two pieces of one line meet at, each piece's far end either side of it
    let through = |v: usize| -> Option<(V,V,[usize;2])> {
        let [x,y] = ends[v][..] else { return None };
        if x == y || !line(x) || !line(y) { return None }
        let far = |e: usize| { let w = b.edges()[e].v; b[if w[0].index() == v { w[1] } else { w[0] }].p };
        let (p,m,q) = (far(x),b.vertices()[v].p,far(y));
        (segment_distance(m,p,q) <= tol).then(|| (p,unit(sub(q,p)),[x,y]))
    };
    let mut laid: Vec<Option<(V,V)>> = vec![None;b.edges().len()];
    for v in 0..b.vertices().len() {
        let Some((p,d,pair)) = through(v) else { continue };
        // a chain of pieces lies on the line its first two are given
        let on = pair.iter().find_map(|&e| laid[e]).unwrap_or((p,d));
        for e in pair { laid[e] = Some(on); }
    }
    if laid.iter().all(Option::is_none) { return b }
    let mut turned = vec![false;b.edges().len()];
    let mut out = b.clone().edit();
    for (e,on) in laid.iter().enumerate() {
        let Some((p,d)) = *on else { continue };
        let v = b.edges()[e].v;
        let t = v.map(|w| dot(sub(b[w].p,p),d));
        turned[e] = t[0] > t[1];
        let (t,v) = if turned[e] { ([t[1],t[0]],[v[1],v[0]]) } else { (t,v) };
        let curve = EdgeCurve::Curve(Curve::Line {p,d});
        out.replace_edge(EdgeId::new(e),curve,t,v);
        out.carry_edge_tol(EdgeId::new(e),&b.edges()[e]);
    }
    out.map_coedges(|_,_,_,c| if turned[c.edge.index()] {
        c.reversed = !c.reversed;
        c.pcurve = c.pcurve.turned().expect("an edge read by its own curve is not laid");
    });
    super::boolean::rejoined(out.finish())
}

/// **Faces of `solid` in classes, one for each surface they lie on**: one surface by the rule a
/// Boolean's faces are (`fillet::one_surface`), and facing one way.
pub(crate) fn surface_classes(solid: &Brep,set: &BTreeSet<usize>,tol: f64) -> Vec<Vec<usize>> {
    let mut classes: Vec<Vec<usize>> = Vec::new();
    for &f in set {
        let face = &solid.faces()[f];
        match classes.iter_mut().find(|c| solid.faces()[c[0]].reversed == face.reversed && one_surface(solid,c[0],f,tol)) {
            Some(c) => c.push(f),
            None => classes.push(vec![f]),
        }
    }
    classes
}

/// **How far a sheet run on past a face of `solid` reaches**: the corners of the solid's box
/// grown by half its size.
pub(crate) fn reach(solid: &Brep) -> Vec<V> {
    let (lo,hi) = solid.bounds();
    let grow = solid.size()/2.;
    (0..8).map(|k| [0,1,2].map(|i| if k>>i & 1 == 1 { hi[i]+grow } else { lo[i]-grow })).collect()
}

/// **Each class's faces run on as one sheet** of their surface (`run_on`, `sheet`), as far as
/// `reach`: the faces round those an edit (`what`, "deleted") takes.
pub(crate) fn run_on_sheets(solid: &Brep,classes: &[Vec<usize>],reach: &[V],what: &str) -> Result<Vec<Brep>,KernelError> {
    classes.iter().map(|class| {
        let face = &solid.faces()[class[0]];
        let own: Vec<[[f64;2];2]> = class.iter().map(|&f| face_parameters(solid,f)).collect();
        let [u,v] = run_on(&face.surface,&own,reach,solid.size()).map_err(|m| m.saying(|m| format!("{} round the faces {what}: {m}",named(face))))?;
        sheet(&face.surface,face.reversed,u,v).map_err(|m| m.saying(|m| format!("{} run on: {m}",named(face))))
    }).collect()
}

/// Each face of a class on its first face's own surface, and that first face: a sheet's piece and
/// the faces of its class read as that face's.
pub(crate) fn hosts(solid: &Brep,classes: &[Vec<usize>]) -> BTreeMap<usize,usize> {
    classes.iter()
        .flat_map(|c| c.iter().filter(|&&f| solid.faces()[f].surface == solid.faces()[c[0]].surface).map(move |&f| (f,c[0]))).collect()
}

/// The operand and its face that a face of `complex` was first laid from.
pub(crate) fn first(complex: &Complex,f: usize) -> (usize,usize) { (complex.origins[f][0].operand,complex.origins[f][0].face) }

/// **The cells `keep` keeps of `complex`, whole and checked**, each piece read as one of the face
/// `origin` says (`boolean::selection_by`), so the edges between two pieces of one origin are
/// healed out (`laid_between`), and a straight edge run on is one (`straightened`);
/// refused, saying `what` was done, where it does not check.
pub(crate) fn selected(complex: &Complex,keep: &[bool],origin: &dyn Fn(usize) -> (usize,usize),tol: f64,what: &str)
    -> Result<Brep,KernelError> {
    let laid = laid_between(complex,origin);
    let out = straightened(selection_by(complex,&|c| keep[c],origin,&|e| laid[e])?,tol);
    out.check(tol).map_err(|e| e.saying(|m| format!("{what}: {m}")))?;
    Ok(out)
}

/// **The edges to heal out of a selection** whose pieces `origin` reads as one face's (a sheet's
/// piece as its face's): an edge the arrangement's meetings laid, and one between two pieces of
/// one origin — distinct faces of the complex from distinct operands' faces, facing one way, that
/// read the edge at one place of their surface (a seam's two sides do not).
fn laid_between(complex: &Complex,origin: &dyn Fn(usize) -> (usize,usize)) -> Vec<bool> {
    let first = |f: usize| first(complex,f);
    complex.b.uses().iter().enumerate().map(|(e,u)| complex.met[e] || {
        let mut by_origin: BTreeMap<(usize,usize),Vec<crate::topo::EdgeUse>> = BTreeMap::new();
        for &x in u { by_origin.entry(origin(x.face.index())).or_default().push(x); }
        by_origin.values().any(|w| {
            let &[a,b] = &w[..] else { return false };
            if a.face == b.face || first(a.face.index()) == first(b.face.index()) || complex.b[a.face].reversed != complex.b[b.face].reversed { return false }
            let edge = &complex.b.edges()[e];
            let t = (edge.t[0]+edge.t[1])/2.;
            let at = |x: crate::topo::EdgeUse| {
                let face = &complex.b[x.face];
                face.loops[x.lp][x.at].pcurve.at(t,edge,&face.surface,complex.b.vertices())
            };
            let (p,q) = (at(a),at(b));
            (p[0]-q[0]).abs().max((p[1]-q[1]).abs()) <= 1e-9*(1.+p[0].abs().max(p[1].abs()))
        })
    }).collect()
}

/// A face as the kernel says it: its name, else its surface's kind.
pub(crate) fn named(f: &Face) -> String {
    if f.name.is_empty() { format!("the {} face",f.surface.kind()) } else { format!("the face `{}` ({})",f.name,f.surface.kind()) }
}

/// The box of `s`'s parameters a sheet running on past faces `own` (each one's box) covers: the
/// faces', and as far as `reach` (points of space) stands from them along the surface — a plane and
/// a cylinder or a cone along their straight parameters over the reach's extent; a closed
/// parameter (a turn, a sphere's latitude, a torus's tube) whole. A cone is run on toward its apex
/// no nearer it than a twentieth of `size`, unless a face reaches nearer, and to the apex itself
/// where a face reaches it.
pub(crate) fn run_on(s: &Surface,own: &[[[f64;2];2]],reach: &[V],size: f64) -> Result<[[f64;2];2],KernelError> {
    let mut u = [f64::INFINITY,f64::NEG_INFINITY];
    let mut v = [f64::INFINITY,f64::NEG_INFINITY];
    for b in own {
        u = [u[0].min(b[0][0]),u[1].max(b[0][1])];
        v = [v[0].min(b[1][0]),v[1].max(b[1][1])];
    }
    // a period whole, started where it holds the faces' middle half a turn either side
    let whole = |r: [f64;2]| { let m = (r[0]+r[1])/2.; [m-TAU/2.,m+TAU/2.] };
    let span = |f: &Frame,axis: V,lo: [f64;2]| -> [f64;2] {
        reach.iter().fold(lo,|r,&p| { let x = dot(sub(p,f.o),axis); [r[0].min(x),r[1].max(x)] })
    };
    Ok(match *s {
        Surface::Plane(ref f) => [span(f,f.x,u),span(f,f.y,v)],
        Surface::Cylinder(ref f,_) => [whole(u),span(f,f.z,v)],
        Surface::Cone(ref f,r,a) => {
            let (sa,ca) = a.dsin_cos();
            let h = span(f,f.z,[v[0]*ca,v[1]*ca]);
            let mut sv = [h[0]/ca,h[1]/ca];
            // the apex's side: the faces' radius r + v sin α is positive
            // reaching it, as a face ending in the apex does, the sheet ends there, in its apex
            // (`sheet`'s degenerate edge), read where the faces' own end is within roundoff of it
            let near = size/20.;
            if sa != 0. {
                let apex = -r/sa;
                let at_apex = |w: f64| apex_at(r,sa,w);
                if sa > 0. {
                    sv[0] = if at_apex(v[0]) { apex } else { sv[0].max((apex+near/sa).min(v[0])) }
                } else {
                    sv[1] = if at_apex(v[1]) { apex } else { sv[1].min((apex+near/sa).max(v[1])) }
                }
            }
            [whole(u),sv]
        }
        Surface::Sphere(..) => [whole(u),[-FRAC_PI_2,FRAC_PI_2]],
        Surface::Torus(..) => [whole(u),whole(v)],
        _ => return Err(KernelError::failed(format!("a {} face is not run on past its edges",s.kind()))),
    })
}

/// Whether a cone of radius `r` at its origin, its half-angle's sine `sa`, has its apex at its
/// parameter `v` along the side: its parallel's radius `r + v·sa` nothing to within roundoff of the
/// two terms it is the difference of.
fn apex_at(r: f64,sa: f64,v: f64) -> bool { (r+v*sa).abs() <= 1e-12*(r.abs()+(v*sa).abs()) }

/// **A sheet of `s`** over the box `u × v` of its parameters, its face `reversed` as given: one
/// face bounded by its four parameter lines, a closed parameter's two (a whole turn's) one seam
/// used both ways, a sphere's latitude at a pole and a cone's parallel at its apex a degenerate
/// edge. Every edge's curve is the
/// surface's own parameter line, read at the parameter running along it, and every pcurve the
/// segment it is.
pub(crate) fn sheet(s: &Surface,reversed: bool,u: [f64;2],v: [f64;2]) -> Result<Brep,KernelError> {
    if !(u[1] > u[0] && v[1] > v[0]) { return Err(KernelError::failed(format!("no sheet over {u:?} × {v:?}"))) }
    let periods = s.periods();
    let span = [u[1]-u[0],v[1]-v[0]];
    let closed = [0,1].map(|k| periods[k].is_some_and(|p| (span[k]-p).abs() <= 1e-12*p));
    let pole = |v: f64| match *s {
        Surface::Sphere(..) => (v.abs()-FRAC_PI_2).abs() <= 1e-12,
        Surface::Cone(_,r,a) => apex_at(r,a.dsin(),v),
        _ => false,
    };
    let mut b = Brep::editor();
    // the corners (u0, v0), (u1, v0), (u1, v1), (u0, v1), one where a closed parameter or a pole
    // makes them one
    let c00 = b.vertex(s.point([u[0],v[0]]));
    let c10 = if closed[0] || pole(v[0]) { c00 } else { b.vertex(s.point([u[1],v[0]])) };
    let c01 = if closed[1] { c00 } else { b.vertex(s.point([u[0],v[1]])) };
    let c11 = if closed[1] { c10 } else if closed[0] || pole(v[1]) { c01 } else { b.vertex(s.point([u[1],v[1]])) };
    // the line of constant v (`along_u`) or u, from its first parameter to its last
    let iso = |b: &mut super::topo::Editor,along_u: bool,at: f64,ends: [VertexId;2]| -> Result<EdgeId,KernelError> {
        let t = if along_u { u } else { v };
        if along_u && pole(at) { return Ok(b.edge(EdgeCurve::Degenerate,t,ends)) }
        Ok(b.edge(EdgeCurve::Curve(parameter_line(s,along_u,at)?),t,ends))
    };
    let bottom = iso(&mut b,true,v[0],[c00,c10])?;
    let right = iso(&mut b,false,u[1],[c10,c11])?;
    let top = if closed[1] { bottom } else { iso(&mut b,true,v[1],[c01,c11])? };
    let left = if closed[0] { right } else { iso(&mut b,false,u[0],[c00,c01])? };
    let line = |a: Uv,z: Uv| Pcurve::Line {a,b:z};
    let mut l = vec![
        Coedge {edge:bottom,reversed:false,pcurve:line([u[0],v[0]],[u[1],v[0]])},
        Coedge {edge:right,reversed:false,pcurve:line([u[1],v[0]],[u[1],v[1]])},
        Coedge {edge:top,reversed:true,pcurve:line([u[0],v[1]],[u[1],v[1]])},
        Coedge {edge:left,reversed:true,pcurve:line([u[0],v[0]],[u[0],v[1]])},
    ];
    // counter-clockwise in the parameters as built: the face's material normal the surface's;
    // walked the other way for a reversed face
    if reversed { l = reverse_loop(l); }
    b.face(Face {surface:s.clone(),reversed,loops:vec![l],name:Default::default()});
    Ok(b.finish())
}

/// The line of `s`'s parameters at `at` — of constant `v` where `along_u`, read at `u`, else of
/// constant `u`, read at `v` — as a curve whose parameter is that one.
fn parameter_line(s: &Surface,along_u: bool,at: f64) -> Result<Curve,KernelError> {
    let round = |f: &Frame,u: f64| add(scale(f.x,u.dcos()),scale(f.y,u.dsin()));
    let meridian = |o: V,e: V,z: V,r: f64| Curve::Circle(Frame {o,x:e,y:z,z:cross(e,z)},r);
    Ok(match (s,along_u) {
        (Surface::Plane(f),true) => Curve::Line {p:add(f.o,scale(f.y,at)),d:f.x},
        (Surface::Plane(f),false) => Curve::Line {p:add(f.o,scale(f.x,at)),d:f.y},
        (Surface::Cylinder(f,r),true) => Curve::Circle(Frame {o:add(f.o,scale(f.z,at)),..*f},*r),
        (Surface::Cylinder(f,r),false) => Curve::Line {p:add(f.o,scale(round(f,at),*r)),d:f.z},
        (&Surface::Cone(ref f,r,a),true) => {
            let rho = r+at*a.dsin();
            if !(rho > 0.) { return Err(KernelError::failed(format!("a cone's parallel at {at} has no radius"))) }
            Curve::Circle(Frame {o:add(f.o,scale(f.z,at*a.dcos())),..*f},rho)
        }
        (&Surface::Cone(ref f,r,a),false) => {
            let e = round(f,at);
            Curve::Line {p:add(f.o,scale(e,r)),d:add(scale(e,a.dsin()),scale(f.z,a.dcos()))}
        }
        (&Surface::Sphere(ref f,r),true) => Curve::Circle(Frame {o:add(f.o,scale(f.z,r*at.dsin())),..*f},r*at.dcos()),
        (&Surface::Sphere(ref f,r),false) => meridian(f.o,round(f,at),f.z,r),
        (&Surface::Torus(ref f,big,r),true) => Curve::Circle(Frame {o:add(f.o,scale(f.z,r*at.dsin())),..*f},big+r*at.dcos()),
        (&Surface::Torus(ref f,big,r),false) => { let e = round(f,at); meridian(add(f.o,scale(e,big)),e,f.z,r) }
        _ => return Err(KernelError::failed(format!("a {} surface's parameter lines are not drawn",s.kind()))),
    })
}
