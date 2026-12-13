//! A convex polyhedron translated along a segment has support function
//! h(n) + max(n·start, n·end). A support face at either end, a parallel
//! face extended in its plane, or an edge whose normal cone straddles
//! n·D = 0 therefore describes a complete exposed patch. No other pose
//! can bury any of it. Use the original incidences to sew these patches.
use crate::topo::{Brep,Coedge,EdgeCurve,Editor,Face,Pcurve,VertexId};
use crate::util::space::{cross,dot,norm,scale,sub,unit};
use crate::{Curve,Frame,Surface,Trajectory,V};
use std::collections::BTreeMap;

/// A linear form takes its maximum on a polygon at a vertex. Check
/// that each outward plane supports the entire closed shell.
pub(in crate::swept) fn supports(tool: &Brep,margin: f64) -> Option<Vec<(V,V)>> {
    if !tool.closed() || tool.shells().len() != 1 || tool.vertices().is_empty() ||
        !tool.edges().iter().all(|e| matches!(e.curve,EdgeCurve::Curve(Curve::Line {..}))) {
        return None
    }
    tool.faces().iter().map(|face| {
        let Surface::Plane(f) = face.surface else { return None };
        let n = if face.reversed { scale(f.z,-1.) } else { f.z };
        if tool.vertices().iter().any(|v| dot(n,sub(v.p,f.o)) > margin) { return None }
        Some((f.o,n))
    }).collect()
}

pub(in crate::swept) fn slide(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Option<Brep> {
    let [start,end] = roll.map(|t| path.pose(t).ok());
    let poses = [start?,end?];
    let d = sub(poses[1].point([0.;3]),poses[0].point([0.;3]));
    let length = norm(d);
    if !(tol > 0. && tol.is_finite() && length > tol && length.is_finite()) { return None }
    let eps = (1e-12*tool.size()).min(tol*0.01);
    let planes = supports(tool,eps)?;
    // For a parallel face, retain each edge at the pose selected by
    // the adjacent face. Two parallel faces share an edge along D,
    // which is extended between the retained chains in both loops.
    let side = planes.iter().map(|&(_,n)| {
        let h = dot(n,d);
        if h.abs() <= eps.min(32.*f64::EPSILON*length) { Some(0) }
        else if h.abs() <= tol { None }
        else { Some(if h > 0. { 1 } else { -1 }) }
    }).collect::<Option<Vec<_>>>()?;
    let mut out = Editor::new();
    let mut vertices = BTreeMap::new();
    let mut edges = BTreeMap::new();
    let mut polygon = |keys: Vec<(VertexId,usize)>,n: V,name| {
        let mut ids = Vec::new();
        for key @ (v,k) in keys {
            let id = *vertices.entry(key).or_insert_with(|| out.vertex(poses[k].point(tool[v].p)));
            if ids.last() != Some(&id) { ids.push(id) }
        }
        if ids.first() == ids.last() { ids.pop(); }
        if ids.len() < 3 { return None }
        let surface = Surface::Plane(Frame::about(out[ids[0]].p,n));
        let mut boundary = Vec::new();
        for i in 0..ids.len() {
            let (a,b) = (ids[i],ids[(i+1)%ids.len()]);
            let pair = [a.min(b),a.max(b)];
            let [p,q] = pair.map(|v| out[v].p);
            let delta = sub(q,p);
            if norm(delta) <= tol { return None }
            let edge = *edges.entry(pair).or_insert_with(|| {
                out.edge(EdgeCurve::Curve(Curve::Line {p,d:unit(delta)}),[0.,norm(delta)],pair)
            });
            let pcurve = Pcurve::Line {a:surface.inverse(p),b:surface.inverse(q)};
            boundary.push(Coedge {edge,reversed:a>b,pcurve});
        }
        out.face(Face {surface,reversed:false,loops:vec![boundary],name});
        Some(())
    };
    for (i,f) in tool.faces().iter().enumerate() {
        let [boundary] = f.loops.as_slice() else { return None };
        let mut keys = Vec::new();
        for c in boundary {
            let [u,v] = tool.edge_uses(c.edge) else { return None };
            let j = if u.face.index() == i { v.face } else { u.face }.index();
            let [a,b] = tool.ends(c);
            let s = if side[i] == 0 { side[j] } else { side[i] };
            if s != 0 {
                let k = usize::from(s > 0);
                keys.extend([(a,k),(b,k)]);
            } else if norm(cross(unit(sub(tool[b].p,tool[a].p)),d)) > eps {
                // Coplanar subdivisions of an extended face.
                return None
            }
            if side[i] > 0 && side[j] < 0 {
                let n = cross(sub(tool[b].p,tool[a].p),d);
                if norm(n) <= tol*length { return None }
                polygon(vec![(a,0),(b,0),(b,1),(a,1)],unit(n),format!("silhouette {}",c.edge.index()).into())?;
            }
        }
        polygon(keys,planes[i].1,f.name.clone())?;
    }
    out.measure_tolerances();
    out.certify_single_shell().ok()?;
    out.finish_checked(tol).ok()
}
