//! Remove the artificial time seams of trimmed contact bands. Do this
//! after the stock cut so the intersection solver still sees the original
//! regular charts, including any branches beyond the stock.
use crate::geom::Surface;
use crate::topo::{Brep,EdgeId,Face,FaceSource,Pcurve};
use crate::util::space::distance;
use std::sync::Arc;

/// A common rim can be only part of a knot line after trimming. Require
/// matching linear pcurves, a single shared edge and compatible normals
/// along the retained stretch. Never weld across a change of generator.
fn across(f: &Face,g: &Face,edge: EdgeId,tol: f64) -> Option<Face> {
    if f.name != g.name || f.name.face.is_empty() || f.reversed != g.reversed { return None }
    let (Surface::BSpline(frame,a),Surface::BSpline(_,b)) = (&f.surface,&g.surface) else { return None };
    let ([left],[right]) = (&f.loops[..],&g.loops[..]) else { return None };
    let i = left.iter().position(|c| c.edge == edge)?;
    let j = right.iter().position(|c| c.edge == edge)?;
    if left[i].reversed == right[j].reversed { return None }
    let (Pcurve::Line {a:p,b:q},Pcurve::Line {a:r,b:s}) = (&left[i].pcurve,&right[j].pcurve) else { return None };
    let (end,start) = (a.domain()[1][1],b.domain()[1][0]);
    if p[1] != end || q[1] != end || r[1] != start || s[1] != start ||
        (p[0]-r[0]).abs() > 1e-10 || (q[0]-s[0]).abs() > 1e-10 || p[0] == q[0] { return None }
    if left.iter().any(|c| c.edge != edge && right.iter().any(|d| d.edge == c.edge)) { return None }
    for k in 0..=16 {
        let u = p[0]+(q[0]-p[0])*k as f64/16.;
        if distance(f.surface.normal([u,end])?,g.surface.normal([u,start])?) > 1e-5 { return None }
    }
    let (net,shift) = a.joined_v(b,tol)?;
    // Walk each loop starting just after the deleted edge. Its two
    // uses run opposite ways. All remaining space curves stay put.
    let mut boundary = Vec::new();
    for (line,index,d) in [(left,i,0.),(right,j,shift)] {
        for mut c in line[index+1..].iter().chain(&line[..index]).cloned() {
            match &mut c.pcurve {
                Pcurve::Line {a,b} | Pcurve::Inverse {a,b} => { a[1] += d; b[1] += d; }
                Pcurve::Curve(_) => return None,
            }
            boundary.push(c);
        }
    }
    Some(Face {surface:Surface::BSpline(*frame,Arc::new(net)),loops:vec![boundary],..f.clone()})
}

/// Only faces from the cutting operand participate. Follow their original
/// adjacency through successive joins, recording all the generating faces.
/// Keep the ordinary cut if its topology or tolerances cannot be preserved.
pub(super) fn joined(cut: &Brep,tol: f64) -> Option<Brep> {
    if cut.shells().len() != 1 || cut.history().is_empty() { return None }
    let mut faces: Vec<_> = cut.faces().iter().cloned().map(Some).collect();
    let mut parents: Vec<_> = cut.history().iter().map(|h| match h {
        FaceSource::From {operand:1,face} => vec![*face],
        _ => Vec::new(),
    }).collect();
    let mut owner: Vec<_> = (0..faces.len()).collect();
    for edge in cut.edge_ids() {
        let [x,y] = cut.edge_uses(edge) else { continue };
        let root = |mut i: usize| { while owner[i] != i { i = owner[i] } i };
        let (i,j) = (root(x.face.index()),root(y.face.index()));
        if i == j || parents[i].is_empty() || parents[j].is_empty() { continue }
        let (f,g) = (faces[i].as_ref()?,faces[j].as_ref()?);
        if let Some(face) = across(f,g,edge,tol).or_else(|| across(g,f,edge,tol)) {
            owner[j] = i;
            let more = std::mem::take(&mut parents[j]);
            parents[i].extend(more);
            faces[i] = Some(face);
            faces[j] = None;
        }
    }
    if faces.iter().all(Option::is_some) { return None }
    let history = parents.into_iter().enumerate().filter(|(i,_)| faces[*i].is_some()).map(|(i,parents)| {
        if parents.len() > 1 { FaceSource::Generated {parents} } else { cut.history()[i].clone() }
    }).collect();
    let mut ed = cut.clone().edit();
    ed.replace_faces(faces.into_iter().flatten().collect());
    ed.compacted();
    ed.set_history(history);
    ed.certify_single_shell().ok()?;
    ed.finish_checked(tol).ok()
}
