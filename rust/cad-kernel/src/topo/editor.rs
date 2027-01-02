//! **The one writer of a [`Brep`]** (#1081): every operation that builds or edits a boundary goes
//! through [`Editor`], which maintains index validity, per-edge use counts (along and against),
//! loop closure checks, and the rule that tolerances are only ever measured from geometry (never
//! widened by an arbitrary value).
use crate::geom::{Curve,Surface,Uv,V};
use crate::util::context::{count,Count};
use crate::util::space::{distance,norm};
use crate::KernelError;
use std::collections::BTreeMap;
use std::sync::Arc;
use super::{give_all,pole_at,poleless,reverse_loop,same_surface,shell,Brep,Coedge,Edge,EdgeCurve,EdgeId,EdgeUse,Face,FaceId,FaceOrigin,FaceSource,Given,Lump,Pcurve,Shell,ShellId,Vertex,VertexId};

/// **What the edges of an arrangement were read to stand off their faces** (`Brep::standing`), each kept
/// with all it was read from, by its edge: a Boolean reads its edges on the complex's faces, again on
/// the result's, most of them the same faces, and again where poles were closed. A reading is taken
/// for the one asked only where everything it reads is the same: the edge's curve, stretch and ends,
/// the face's surface and the use's pcurve, and the edge's tolerance where the surface has a pole
/// (`on_pole`, the one place a foot asks it).
#[derive(Default)]
pub(crate) struct Readings(BTreeMap<EdgeId,Vec<Reading>>);

#[derive(Clone)]
struct Reading { curve: EdgeCurve,t: [f64;2],ends: [Vertex;2],tol: Option<f64>,surface: Surface,pcurve: Pcurve,gap: f64 }

impl Reading {
    fn of(&self,e: &Edge,ends: [Vertex;2],tol: Option<f64>,surface: &Surface,pcurve: &Pcurve) -> bool {
        let curve = |a: &Curve,b: &Curve| match (a,b) {
            (Curve::BSpline(x),Curve::BSpline(y)) => Arc::ptr_eq(x,y) || x == y,
            (Curve::Traced(x),Curve::Traced(y)) => Arc::ptr_eq(x,y) || x == y,
            _ => a == b,
        };
        self.t == e.t && self.tol == tol && (0..2).all(|k| self.ends[k].p == ends[k].p && self.ends[k].tol == ends[k].tol)
            && match (&self.pcurve,pcurve) {
                (Pcurve::Line {a,b},Pcurve::Line {a:c,b:d}) | (Pcurve::Inverse {a,b},Pcurve::Inverse {a:c,b:d}) => a == c && b == d,
                (Pcurve::Curve(a),Pcurve::Curve(b)) => Arc::ptr_eq(a,b) || curve(a,b),
                _ => false,
            }
            && match (&self.curve,&e.curve) {
                (EdgeCurve::Curve(a),EdgeCurve::Curve(b)) => curve(a,b),
                (EdgeCurve::Degenerate,EdgeCurve::Degenerate) => true,
                _ => false,
            }
            && same_surface(&self.surface,surface)
    }
}

impl Readings {
    /// The same readings, edge `old` of each pair of `to` numbered `new`.
    pub(crate) fn renumbered(&self,to: &BTreeMap<EdgeId,EdgeId>) -> Readings {
        Readings(to.iter().filter_map(|(old,&new)| Some((new,self.0.get(old)?.clone()))).collect())
    }
}

/// A mutable builder/editor for a [`Brep`].
///
/// Tracks each edge's `(along, against)` use counts incrementally as faces are added, modified,
/// or removed, ensures vertex and edge indices stay in bounds, and ensures edge and vertex
/// tolerances are only ever measured from geometry or carried from already-measured topology.
#[derive(Clone,Debug,Default)]
pub struct Editor {
    b: Brep,
    /// Per-edge `(along, against)` use counts across `self.b.faces`.
    use_counts: Vec<(u32,u32)>,
}

impl std::ops::Index<VertexId> for Editor {
    type Output = Vertex;
    #[inline] fn index(&self,id: VertexId) -> &Vertex { &self.b.vertices[id.index()] }
}
impl std::ops::Index<EdgeId> for Editor {
    type Output = Edge;
    #[inline] fn index(&self,id: EdgeId) -> &Edge { &self.b.edges[id.index()] }
}
impl std::ops::Index<FaceId> for Editor {
    type Output = Face;
    #[inline] fn index(&self,id: FaceId) -> &Face { &self.b.faces[id.index()] }
}
impl std::ops::Index<ShellId> for Editor {
    type Output = Shell;
    #[inline] fn index(&self,id: ShellId) -> &Shell { &self.b.shells[id.index()] }
}

impl Editor {
    /// Start building an empty [`Brep`].
    pub fn new() -> Editor { Editor::default() }

    /// Open an existing [`Brep`] for editing.
    pub fn from_brep(mut b: Brep) -> Editor {
        b.forget();
        let mut use_counts = vec![(0u32,0u32);b.edges.len()];
        for c in b.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            let u = &mut use_counts[c.edge.index()];
            if c.reversed { u.1 += 1 } else { u.0 += 1 }
        }
        Editor {b,use_counts}
    }

    // ---- Read-only inspection while editing -----------------------------------------------------

    /// Borrow the in-progress [`Brep`] for read-only queries (`bounds`, `uses`, `check`, etc.).
    pub fn as_brep(&self) -> &Brep { &self.b }
    /// The vertices so far.
    pub fn vertices(&self) -> &[Vertex] { &self.b.vertices }
    /// The edges so far.
    pub fn edges(&self) -> &[Edge] { &self.b.edges }
    /// The faces so far.
    pub fn faces(&self) -> &[Face] { &self.b.faces }
    /// The known surface meetings so far.
    pub fn given(&self) -> &[Given] { &self.b.given }
    /// How many times edge `e` is currently used `(along, against)` across all faces.
    pub fn edge_use_count(&self,e: EdgeId) -> (u32,u32) { self.use_counts[e.index()] }
    /// The first and last vertex of a coedge, in its walking direction.
    pub(crate) fn ends(&self,c: &Coedge) -> [VertexId;2] { self.b.ends(c) }
    /// The parameters at the start and end of a coedge, in its walking direction.
    pub fn uv_ends(&self,f: &Face,c: &Coedge) -> [Uv;2] { self.b.uv_ends(f,c) }
    /// Signed area of `l` in `f`'s parameter space.
    pub(crate) fn loop_area(&self,f: &Face,l: &[Coedge]) -> f64 { self.b.loop_area(f,l) }
    /// Each edge's uses across the current faces.
    pub fn uses(&self) -> &[Vec<EdgeUse>] { self.b.uses() }
    /// The uses of edge `e` across the current faces.
    pub fn edge_uses(&self,e: EdgeId) -> &[EdgeUse] { self.b.edge_uses(e) }

    /// Whether every face has non-empty closed vertex loops, every non-degenerate edge is used
    /// once along and once against `(1, 1)`, and every degenerate edge is used once.
    pub fn is_closed(&self) -> bool { self.check_topology().is_ok() }

    /// Verify topological invariants using the maintained use counts and loop closure:
    /// every face has at least one non-empty vertex-closed loop, and every edge's use count
    /// matches a closed manifold (`(1, 1)` for curve edges, `1` total for degenerate edges).
    pub fn check_topology(&self) -> Result<(),KernelError> {
        for (fi,f) in self.b.faces.iter().enumerate() {
            if f.loops.is_empty() {
                return Err(KernelError::failed(format!("face {fi} ({}) has no loop",f.name)))
            }
            for (li,l) in f.loops.iter().enumerate() {
                if l.is_empty() {
                    return Err(KernelError::failed(format!("face {fi} ({}): loop {li} is empty",f.name)))
                }
                for (k,c) in l.iter().enumerate() {
                    let next = &l[(k+1)%l.len()];
                    if self.b.ends(c)[1] != self.b.ends(next)[0] {
                        return Err(KernelError::failed(format!("face {fi} ({}): loop {li} breaks after use {k}",f.name)))
                    }
                }
            }
        }
        for (i,(e,&u)) in self.b.edges.iter().zip(&self.use_counts).enumerate() {
            match e.curve {
                EdgeCurve::Degenerate => if u.0+u.1 != 1 {
                    return Err(KernelError::failed(format!("degenerate edge {i} used {} times",u.0+u.1)))
                },
                EdgeCurve::Curve(_) => if u != (1,1) {
                    let (kind,says) = if u.0 == u.1 && u.0 > 1 { (crate::Kind::NotManifold,super::NOT_MANIFOLD) }
                        else { (crate::Kind::Open,super::OPEN) };
                    let mid = e.point(0.5*(e.t[0]+e.t[1]),&self.b.vertices);
                    return Err(KernelError::new(kind,
                        format!("{says}edge {i} ({}) near {:?} used {} times along and {} against",
                            e.curve.kind(),mid.map(|x| (x*1e4).round()/1e4),u.0,u.1))
                        .at(crate::Witness::Point(mid)).of(crate::About::Edge(i)))
                },
            }
        }
        Ok(())
    }

    /// Run full geometric and topological validation at tolerance `tol`.
    pub fn check(&self,tol: f64) -> Result<(),KernelError> { self.b.check(tol) }

    // ---- Vertices -------------------------------------------------------------------------------

    /// Add an exact vertex at `p` (tolerance `0.0`).
    pub fn vertex(&mut self,p: V) -> VertexId {
        self.b.vertices.push(Vertex {p,tol:0.});
        VertexId::new(self.b.vertices.len()-1)
    }

    /// Add a vertex at `p` that merged a point at `farthest`: its tolerance is measured as
    /// `distance(p, farthest)`. Crate-only: `farthest` must be a point the kernel merged, never a
    /// caller's number (a tolerance is measured, never stated).
    pub(crate) fn vertex_merged(&mut self,p: V,farthest: V) -> VertexId {
        self.b.vertices.push(Vertex {p,tol:distance(p,farthest)});
        VertexId::new(self.b.vertices.len()-1)
    }

    /// Copy an existing [`Vertex`] (preserving its already-measured tolerance).
    pub fn copy_vertex(&mut self,v: &Vertex) -> VertexId {
        self.b.vertices.push(*v);
        VertexId::new(self.b.vertices.len()-1)
    }

    /// Carry an already-measured tolerance from another [`Vertex`] onto vertex `v`.
    pub fn carry_vertex_tol(&mut self,v: VertexId,from: &Vertex) {
        let vt = &mut self.b.vertices[v.index()];
        vt.tol = vt.tol.max(from.tol);
    }

    /// Move vertex `v` to position `p`. Its tolerances and its edges' are not read again here (an
    /// edit moving vertices usually replaces their edges' curves next): measure them once the
    /// edit is done (`measure_tolerances`), or `check` holds the old ones.
    pub fn move_vertex(&mut self,v: VertexId,p: V) {
        self.b.vertices[v.index()].p = p;
    }

    /// Replace all vertices with `new_vertices` (copied or measured) and remap every edge's vertex
    /// endpoints through `map`.
    pub(crate) fn remap_vertices(&mut self,map: &[VertexId],new_vertices: Vec<Vertex>) {
        debug_assert!(map.iter().all(|&v| v.index() < new_vertices.len()));
        for e in &mut self.b.edges { e.v = e.v.map(|v| map[v.index()]); }
        self.b.vertices = new_vertices;
    }

    /// Remap every edge's vertex endpoints through `map` without changing the vertex table (call
    /// `compacted()` afterward to drop unused vertices).
    pub(crate) fn reindex_edge_vertices(&mut self,mut map: impl FnMut(VertexId) -> VertexId) {
        let nv = self.b.vertices.len();
        for e in &mut self.b.edges {
            e.v = e.v.map(|v| { let nv_id = map(v); assert!(nv_id.index() < nv,"vertex {nv_id} out of range ({nv})"); nv_id });
        }
    }

    // ---- Edges ----------------------------------------------------------------------------------

    /// Add an exact edge over `curve` from `t[0]` at `v[0]` to `t[1]` at `v[1]` (tolerance `0.0`).
    pub fn edge(&mut self,curve: EdgeCurve,t: [f64;2],v: [VertexId;2]) -> EdgeId {
        let nv = self.b.vertices.len();
        assert!(v[0].index() < nv && v[1].index() < nv,"edge vertices {v:?} out of range ({nv})");
        self.b.invalidate_uses();
        self.b.edges.push(Edge {curve,t,v,tol:0.});
        self.use_counts.push((0,0));
        EdgeId::new(self.b.edges.len()-1)
    }

    /// Copy an existing [`Edge`] with new vertex endpoints `v` (preserving its already-measured
    /// tolerance).
    pub fn copy_edge(&mut self,e: &Edge,v: [VertexId;2]) -> EdgeId {
        let nv = self.b.vertices.len();
        assert!(v[0].index() < nv && v[1].index() < nv,"edge vertices {v:?} out of range ({nv})");
        self.b.invalidate_uses();
        self.b.edges.push(Edge {curve:e.curve.clone(),t:e.t,v,tol:e.tol});
        self.use_counts.push((0,0));
        EdgeId::new(self.b.edges.len()-1)
    }

    /// Copy an existing [`Edge`] onto a sub-span `t` between vertices `v` (preserving its
    /// already-measured tolerance).
    pub fn copy_edge_span(&mut self,e: &Edge,t: [f64;2],v: [VertexId;2]) -> EdgeId {
        let nv = self.b.vertices.len();
        assert!(v[0].index() < nv && v[1].index() < nv,"edge vertices {v:?} out of range ({nv})");
        self.b.invalidate_uses();
        self.b.edges.push(Edge {curve:e.curve.clone(),t,v,tol:e.tol});
        self.use_counts.push((0,0));
        EdgeId::new(self.b.edges.len()-1)
    }

    /// Carry an already-measured tolerance from another [`Edge`] onto edge `e`.
    pub fn carry_edge_tol(&mut self,e: EdgeId,from: &Edge) {
        let ed = &mut self.b.edges[e.index()];
        ed.tol = ed.tol.max(from.tol);
    }

    /// Replace edge `e`'s curve (keeping its span, endpoints, and measured tolerance).
    pub fn set_edge_curve(&mut self,e: EdgeId,curve: EdgeCurve) {
        self.b.edges[e.index()].curve = curve;
    }

    /// Replace edge `e`'s parameter span `t`.
    pub fn set_edge_span(&mut self,e: EdgeId,t: [f64;2]) {
        self.b.edges[e.index()].t = t;
    }

    /// Replace edge `e`'s endpoints `v`.
    pub fn set_edge_ends(&mut self,e: EdgeId,v: [VertexId;2]) {
        let nv = self.b.vertices.len();
        assert!(v[0].index() < nv && v[1].index() < nv,"edge vertices {v:?} out of range ({nv})");
        self.b.edges[e.index()].v = v;
    }

    /// Replace edge `e`'s curve, span, and endpoints, resetting its tolerance to `0.0`.
    pub fn replace_edge(&mut self,e: EdgeId,curve: EdgeCurve,t: [f64;2],v: [VertexId;2]) {
        let nv = self.b.vertices.len();
        assert!(v[0].index() < nv && v[1].index() < nv,"edge vertices {v:?} out of range ({nv})");
        self.b.edges[e.index()] = Edge {curve,t,v,tol:0.};
    }

    /// Replace edge `e` with a copy of `other` (with its already-measured tolerance).
    pub fn set_edge_from(&mut self,e: EdgeId,other: Edge) {
        let nv = self.b.vertices.len();
        assert!(other.v[0].index() < nv && other.v[1].index() < nv,"edge vertices {:?} out of range ({nv})",other.v);
        self.b.edges[e.index()] = other;
    }

    /// Mark edge `e` degenerate (a collapsed pole/apex edge).
    pub fn make_edge_degenerate(&mut self,e: EdgeId) {
        self.b.edges[e.index()].curve = EdgeCurve::Degenerate;
    }

    /// Cut edges at increasing interior parameters `(t, vertex)` listed in `cuts`: each cut edge
    /// keeps its first piece at its original id and appends the remaining pieces, updating every
    /// face's coedges and their pcurves, and keeping edge use counts in sync.
    pub fn cut_edges(&mut self,cuts: &BTreeMap<EdgeId,Vec<(f64,VertexId)>>) -> BTreeMap<EdgeId,Vec<EdgeId>> {
        if !cuts.is_empty() { self.b.invalidate_uses(); }
        let mut pieces = BTreeMap::new();
        for (&e,at) in cuts {
            let edge = self.b.edges[e.index()].clone();
            let t: Vec<f64> = std::iter::once(edge.t[0]).chain(at.iter().map(|c| c.0)).chain([edge.t[1]]).collect();
            let v: Vec<VertexId> = std::iter::once(edge.v[0]).chain(at.iter().map(|c| c.1)).chain([edge.v[1]]).collect();
            let mut ids = vec![e];
            self.b.edges[e.index()].t = [t[0],t[1]];
            self.b.edges[e.index()].v = [v[0],v[1]];
            for k in 1..t.len()-1 {
                let id = self.copy_edge_span(&edge,[t[k],t[k+1]],[v[k],v[k+1]]);
                ids.push(id);
            }
            let Brep {vertices,faces,..} = &mut self.b;
            for f in faces.iter_mut() {
                for l in f.loops.iter_mut() {
                    if !l.iter().any(|c| c.edge == e) { continue }
                    let mut walk = Vec::with_capacity(l.len()+ids.len());
                    for c in l.drain(..) {
                        if c.edge != e { walk.push(c); continue }
                        let uv: Vec<Uv> = match c.pcurve {
                            Pcurve::Curve(_) => Vec::new(),
                            _ => t.iter().map(|&t| c.pcurve.at(t,&edge,&f.surface,vertices)).collect(),
                        };
                        let piece = |k: usize| Coedge {edge:ids[k],reversed:c.reversed,pcurve:match &c.pcurve {
                            Pcurve::Line {..} => Pcurve::Line {a:uv[k],b:uv[k+1]},
                            Pcurve::Inverse {..} => Pcurve::Inverse {a:uv[k],b:uv[k+1]},
                            Pcurve::Curve(p) => Pcurve::Curve(p.clone()),
                        }};
                        if c.reversed { for k in (0..ids.len()).rev() { walk.push(piece(k)); } }
                        else { for k in 0..ids.len() { walk.push(piece(k)); } }
                        // update use_counts for newly added piece edges (original e kept its count)
                        for &id in &ids[1..] {
                            let u = &mut self.use_counts[id.index()];
                            if c.reversed { u.1 += 1 } else { u.0 += 1 }
                        }
                    }
                    *l = walk;
                }
            }
            pieces.insert(e,ids);
        }
        pieces
    }

    /// Reorder the edges according to `order` (a permutation of `0..edges.len()`), remapping all
    /// coedges and use counts accordingly.
    pub(crate) fn reorder_edges(&mut self,order: &[usize]) {
        assert_eq!(order.len(),self.b.edges.len());
        self.b.invalidate_uses();
        let mut to = vec![EdgeId(0);order.len()];
        for (k,&e) in order.iter().enumerate() { to[e] = EdgeId::new(k); }
        self.b.edges = order.iter().map(|&e| self.b.edges[e].clone()).collect();
        self.use_counts = order.iter().map(|&e| self.use_counts[e]).collect();
        for c in self.b.faces.iter_mut().flat_map(|f| f.loops.iter_mut().flatten()) { c.edge = to[c.edge.index()]; }
    }

    // ---- Faces ----------------------------------------------------------------------------------

    fn add_loops_counts(&mut self,loops: &[Vec<Coedge>]) {
        let ne = self.b.edges.len();
        for c in loops.iter().flatten() {
            assert!(c.edge.index() < ne,"coedge edge {} out of range ({ne})",c.edge);
            let u = &mut self.use_counts[c.edge.index()];
            if c.reversed { u.1 += 1 } else { u.0 += 1 }
        }
    }

    fn sub_loops_counts(&mut self,loops: &[Vec<Coedge>]) {
        for c in loops.iter().flatten() {
            let u = &mut self.use_counts[c.edge.index()];
            if c.reversed { u.1 -= 1 } else { u.0 -= 1 }
        }
    }

    fn recount(&mut self) {
        self.use_counts.clear();
        self.use_counts.resize(self.b.edges.len(),(0,0));
        for c in self.b.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            let u = &mut self.use_counts[c.edge.index()];
            if c.reversed { u.1 += 1 } else { u.0 += 1 }
        }
    }

    /// Add a face, validating all coedge edge indices and updating edge use counts.
    pub fn face(&mut self,face: Face) -> FaceId {
        self.clear_shells();
        self.b.history.clear();
        self.add_loops_counts(&face.loops);
        self.b.faces.push(face);
        FaceId::new(self.b.faces.len()-1)
    }

    /// Replace face `fi` wholesale, updating edge use counts.
    pub fn set_face(&mut self,fi: FaceId,face: Face) {
        self.clear_shells();
        self.b.history.clear();
        let old = std::mem::replace(&mut self.b.faces[fi.index()],face);
        self.sub_loops_counts(&old.loops);
        let loops_ref: Vec<(EdgeId,bool)> = self.b.faces[fi.index()].loops.iter().flatten().map(|c| (c.edge,c.reversed)).collect();
        let ne = self.b.edges.len();
        for (edge,rev) in loops_ref {
            assert!(edge.index() < ne,"coedge edge {edge} out of range ({ne})");
            let u = &mut self.use_counts[edge.index()];
            if rev { u.1 += 1 } else { u.0 += 1 }
        }
    }

    /// Replace all faces wholesale, validating coedge edge indices and recomputing edge use counts.
    pub fn replace_faces(&mut self,faces: Vec<Face>) {
        self.clear_shells();
        self.b.history.clear();
        let ne = self.b.edges.len();
        for c in faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            assert!(c.edge.index() < ne,"coedge edge {} out of range ({ne})",c.edge);
        }
        self.b.faces = faces;
        self.recount();
    }

    /// Replace face `fi`'s surface.
    pub fn set_face_surface(&mut self,fi: FaceId,surface: Surface) {
        self.b.faces[fi.index()].surface = surface;
    }

    /// Replace face `fi`'s loops, updating edge use counts.
    pub fn set_face_loops(&mut self,fi: FaceId,loops: Vec<Vec<Coedge>>) {
        self.clear_shells();
        let old = std::mem::replace(&mut self.b.faces[fi.index()].loops,loops);
        self.sub_loops_counts(&old);
        let refs: Vec<(EdgeId,bool)> = self.b.faces[fi.index()].loops.iter().flatten().map(|c| (c.edge,c.reversed)).collect();
        let ne = self.b.edges.len();
        for (edge,rev) in refs {
            assert!(edge.index() < ne,"coedge edge {edge} out of range ({ne})");
            let u = &mut self.use_counts[edge.index()];
            if rev { u.1 += 1 } else { u.0 += 1 }
        }
    }

    /// Update face `fi`'s origin.
    pub fn set_face_name(&mut self,fi: FaceId,name: impl Into<FaceOrigin>) {
        self.b.faces[fi.index()].name = name.into();
    }

    /// Rename faces in place.
    pub fn rename_faces(&mut self,f: impl FnMut(FaceId,&mut FaceOrigin)) {
        self.b.rename_faces(f);
    }

    /// Flip face `fi`'s orientation: negate `reversed` and reverse all its loops, updating counts.
    pub fn flip_face(&mut self,fi: FaceId) {
        self.clear_shells();
        let f = &mut self.b.faces[fi.index()];
        f.reversed = !f.reversed;
        for l in &mut f.loops {
            for c in l.iter() {
                let u = &mut self.use_counts[c.edge.index()];
                if c.reversed { u.1 -= 1; u.0 += 1 } else { u.0 -= 1; u.1 += 1 }
            }
            *l = reverse_loop(std::mem::take(l));
        }
    }

    /// Reverse face `fi`'s loops without toggling `reversed` (e.g. winding a sheet's outer loop).
    pub fn reverse_face_loops(&mut self,fi: FaceId) {
        self.clear_shells();
        for l in &mut self.b.faces[fi.index()].loops {
            for c in l.iter() {
                let u = &mut self.use_counts[c.edge.index()];
                if c.reversed { u.1 -= 1; u.0 += 1 } else { u.0 -= 1; u.1 += 1 }
            }
            *l = reverse_loop(std::mem::take(l));
        }
    }

    /// Swap two loops of face `fi` (e.g. moving the outer loop into slot `0`).
    pub fn swap_face_loops(&mut self,fi: FaceId,a: usize,b: usize) {
        self.b.invalidate_uses();
        self.b.faces[fi.index()].loops.swap(a,b);
    }

    /// Replace one coedge of face `fi`, loop `li`, position `ci`, updating edge use counts.
    pub fn replace_coedge(&mut self,fi: FaceId,li: usize,ci: usize,co: Coedge) {
        self.clear_shells();
        let ne = self.b.edges.len();
        assert!(co.edge.index() < ne,"coedge edge {} out of range ({ne})",co.edge);
        let old = std::mem::replace(&mut self.b.faces[fi.index()].loops[li][ci],co);
        let u = &mut self.use_counts[old.edge.index()];
        if old.reversed { u.1 -= 1 } else { u.0 -= 1 }
        let c = &self.b.faces[fi.index()].loops[li][ci];
        let u = &mut self.use_counts[c.edge.index()];
        if c.reversed { u.1 += 1 } else { u.0 += 1 }
    }

    /// Mutate coedges across all faces (e.g. updating pcurves or remapping edges), then refresh
    /// edge use counts and verify every coedge edge index stays in bounds.
    pub fn map_coedges(&mut self,mut f: impl FnMut(FaceId,usize,usize,&mut Coedge)) {
        self.clear_shells();
        for (fi,face) in self.b.faces.iter_mut().enumerate() {
            for (li,lp) in face.loops.iter_mut().enumerate() {
                for (ci,co) in lp.iter_mut().enumerate() {
                    f(FaceId::new(fi),li,ci,co);
                }
            }
        }
        let ne = self.b.edges.len();
        for c in self.b.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            assert!(c.edge.index() < ne,"coedge edge {} out of range ({ne})",c.edge);
        }
        self.recount();
    }

    /// Remove coedges from every loop for which `keep(fi, li, ci, c)` is false, updating counts.
    pub fn retain_coedges(&mut self,mut keep: impl FnMut(FaceId,usize,usize,&Coedge) -> bool) {
        self.clear_shells();
        for (fi,face) in self.b.faces.iter_mut().enumerate() {
            for (li,lp) in face.loops.iter_mut().enumerate() {
                let mut ci = 0;
                lp.retain(|c| { let k = keep(FaceId::new(fi),li,ci,c); ci += 1; k });
            }
        }
        self.recount();
    }

    /// Keep only faces matching `keep(fi, face)`, updating edge use counts and history.
    pub fn retain_faces(&mut self,mut keep: impl FnMut(FaceId,&Face) -> bool) {
        self.clear_shells();
        let keep_mask: Vec<bool> = self.b.faces.iter().enumerate().map(|(i,f)| keep(FaceId::new(i),f)).collect();
        let mut i = 0;
        self.b.faces.retain(|_| { let k = keep_mask[i]; i += 1; k });
        if self.b.history.len() == keep_mask.len() {
            let mut j = 0;
            self.b.history.retain(|_| { let k = keep_mask[j]; j += 1; k });
        }
        self.recount();
    }

    /// Truncate the face list to `len`, updating edge use counts and history.
    pub fn truncate_faces(&mut self,len: usize) {
        self.clear_shells();
        self.b.faces.truncate(len);
        if self.b.history.len() > len { self.b.history.truncate(len); }
        self.recount();
    }

    /// Remove and return the last face, updating edge use counts and history.
    pub fn pop_face(&mut self) -> Option<Face> {
        let f = self.b.faces.pop()?;
        self.clear_shells();
        if self.b.history.len() > self.b.faces.len() { self.b.history.pop(); }
        self.sub_loops_counts(&f.loops);
        Some(f)
    }

    // ---- Provenance history ---------------------------------------------------------------------

    /// Record per-face derivation history (either empty, or one [`FaceSource`] per face).
    pub fn set_history(&mut self,history: Vec<FaceSource>) {
        assert!(history.is_empty() || history.len() == self.b.faces.len(),
            "history length ({}) must be empty or match face count ({})",history.len(),self.b.faces.len());
        self.b.history = history;
    }

    /// Clear per-face derivation history.
    pub fn clear_history(&mut self) {
        self.b.history.clear();
    }

    // ---- Shells and lumps -----------------------------------------------------------------------

    /// Record certified shells and lumps on the boundary: refused, and nothing recorded, where they
    /// do not partition all faces or nest outward outer shells with inward voids consistently.
    pub fn set_shells(&mut self,shells: Vec<Shell>,lumps: Vec<Lump>) -> Result<(),KernelError> {
        shell::verify_shells(&self.b,&shells,&lumps)?;
        self.b.shells = shells;
        self.b.lumps = lumps;
        Ok(())
    }

    /// Certify that the boundary is a single outward connected shell (one lump, no voids): refused,
    /// and nothing recorded, where it is empty, not closed (`check_topology`), or of more than one
    /// connected shell.
    pub fn certify_single_shell(&mut self) -> Result<(),KernelError> {
        if self.b.faces.is_empty() { return Err(KernelError::failed("cannot certify shells on an empty boundary")) }
        self.check_topology()?;
        let cs = shell::connected_shells(&self.b);
        if cs.len() != 1 { return Err(KernelError::failed(format!("expected a single connected shell, found {}",cs.len()))) }
        self.b.shells = vec![Shell {faces:(0..self.b.faces.len()).map(FaceId::new).collect(),outward:true}];
        self.b.lumps = vec![Lump {outer:ShellId(0),voids:Vec::new()}];
        Ok(())
    }

    /// Clear certified shells and lumps (called automatically on structural edits).
    pub fn clear_shells(&mut self) {
        self.b.invalidate_uses();
        self.b.shells.clear();
        self.b.lumps.clear();
    }

    // ---- Whole-boundary operations --------------------------------------------------------------

    /// Append `other`'s vertices, edges, faces, and known meetings (sharing nothing). Clears any
    /// certified shell nesting and history since the combined boundaries have not been checked.
    pub fn join(&mut self,other: &Brep) {
        self.clear_shells();
        self.b.history.clear();
        let (nv,ne) = (self.b.vertices.len() as u32,self.b.edges.len() as u32);
        self.b.vertices.extend(other.vertices.iter().copied());
        self.b.edges.extend(other.edges.iter().cloned().map(|mut e| { e.v = e.v.map(|v| VertexId(v.0+nv)); e }));
        self.use_counts.resize(self.b.edges.len(),(0,0));
        for mut f in other.faces.iter().cloned() {
            for co in f.loops.iter_mut().flatten() {
                co.edge = EdgeId(co.edge.0+ne);
                let u = &mut self.use_counts[co.edge.index()];
                if co.reversed { u.1 += 1 } else { u.0 += 1 }
            }
            self.b.faces.push(f);
        }
        give_all(&mut self.b.given,&other.given);
    }

    /// Record a surface meeting known by construction.
    pub fn give(&mut self,g: Given) { give_all(&mut self.b.given,&[g]); }
    /// Record multiple surface meetings known by construction.
    pub fn give_all(&mut self,more: &[Given]) { give_all(&mut self.b.given,more); }
    /// Replace the known surface meetings.
    pub fn set_given(&mut self,given: Vec<Given>) { self.b.given = given; }
    /// Clear all known surface meetings.
    pub fn clear_given(&mut self) { self.b.given.clear(); }

    /// Close loops passing through surface poles by inserting degenerate pole edges where needed.
    pub fn close_poles(&mut self) { self.close_poles_to(0.) }

    /// `close_poles` of a boundary built to the tolerance `floor`: an end that near a pole is at it, though
    /// no edge records a gap so small.
    pub(crate) fn close_poles_to(&mut self,floor: f64) {
        if self.b.close_poles_inner(floor) { self.recount(); }
    }

    /// Measure every edge's and vertex's tolerance directly from the geometry (`standing` and
    /// curve-end-to-vertex gaps).
    pub fn measure_tolerances(&mut self) { self.b.measure_tolerances_inner(); }

    /// Measure a single edge's tolerance from its curve ends, vertices, and the faces using it.
    pub fn measure_edge(&mut self,e: EdgeId) {
        let ei = e.index();
        let mut gap = 0_f64;
        for (fi,f) in self.b.faces.iter().enumerate() {
            for c in f.loops.iter().flatten() {
                if c.edge == e { gap = gap.max(self.b.standing(FaceId::new(fi),c)); }
            }
        }
        let ed = &self.b.edges[ei];
        let ends = match &ed.curve {
            EdgeCurve::Curve(c) => (0..2).map(|k| {
                let d = distance(c.point(ed.t[k]),self.b.vertices[ed.v[k].index()].p);
                let vt = &mut self.b.vertices[ed.v[k].index()];
                vt.tol = vt.tol.max(d);
                d
            }).fold(0_f64,f64::max),
            EdgeCurve::Degenerate => 0.,
        };
        let ed = &mut self.b.edges[ei];
        ed.tol = ed.tol.max(gap.max(ends));
    }

    /// Measure edge `e`'s end-to-vertex gaps (only raising `e.tol` when the measured gap exceeds
    /// `floor`, matching tolerant pool construction).
    pub(crate) fn measure_edge_ends(&mut self,e: EdgeId,floor: f64) {
        let ed = &self.b.edges[e.index()];
        let EdgeCurve::Curve(c) = &ed.curve else { return };
        let gap = (0..2).map(|k| distance(c.point(ed.t[k]),self.b.vertices[ed.v[k].index()].p)).fold(0_f64,f64::max);
        if gap > floor { self.b.edges[e.index()].tol = self.b.edges[e.index()].tol.max(gap); }
    }

    /// **Each vertex measured to the ends of its edges' images too**: a pcurve fitted to its curve
    /// within `tol` ends off the curve's end by up to that, so a vertex measured to the curves
    /// alone can have two images of a loop end farther apart than twice its tolerance
    /// (`corner_apart`; 2.5e-10 over, on the tapered worm from 1.3 to 3.3, #1121). An image ending
    /// farther than `tol` off its curve is wrong, and is left to `check`; one within `tol` of the
    /// vertex needs nothing.
    pub(crate) fn measure_image_ends(&mut self,tol: f64) {
        let mut off = vec![0f64;self.b.vertices.len()];
        for f in &self.b.faces {
            for c in f.loops.iter().flatten() {
                let e = &self.b.edges[c.edge.index()];
                if let EdgeCurve::Degenerate = e.curve { continue }
                let (uvs,vs) = (self.b.uv_ends(f,c),self.b.ends(c));
                let ends = if c.reversed { [e.t[1],e.t[0]] } else { e.t };
                for k in 0..2 {
                    let q = f.surface.point(uvs[k]);
                    let v = vs[k].index();
                    let d = distance(q,self.b.vertices[v].p);
                    if d > tol && distance(q,e.point(ends[k],&self.b.vertices)) <= tol { off[v] = off[v].max(d); }
                }
            }
        }
        for (v,d) in self.b.vertices.iter_mut().zip(off) { v.tol = v.tol.max(d); }
    }

    /// Each edge of `known` measured on the faces laid since against its uses' own pcurves (`standing`),
    /// what `check` reads: how far it was known to stand off what was merged into it is read against
    /// that curve, and a pcurve ends at the vertex's foot, off that by up to the vertex's tolerance.
    /// Taken only past `floor` and up to the bar given with the edge: a pcurve farther off is wrong,
    /// and is left to `check`.
    /// Each is read once (`Readings`).
    pub(crate) fn measure_merged(&mut self,known: &BTreeMap<EdgeId,f64>,floor: f64,read: &mut Readings) { self.measure_merged_on(known,floor,read,|_| true) }

    /// `measure_merged` again once `close_poles` has seated the uses that end at a pole on its row: on the
    /// faces with one, the others' uses being what they were.
    pub(crate) fn measure_merged_at_poles(&mut self,known: &BTreeMap<EdgeId,f64>,floor: f64,read: &mut Readings) {
        self.measure_merged_on(known,floor,read,|f| !poleless(&f.surface))
    }

    fn measure_merged_on(&mut self,known: &BTreeMap<EdgeId,f64>,floor: f64,read: &mut Readings,asked: impl Fn(&Face) -> bool) {
        if known.is_empty() { return }
        for fi in 0..self.b.faces.len() {
            if !asked(&self.b.faces[fi]) { continue }
            for (li,k) in (0..self.b.faces[fi].loops.len()).flat_map(|li| (0..self.b.faces[fi].loops[li].len()).map(move |k| (li,k))).collect::<Vec<_>>() {
                let c = &self.b.faces[fi].loops[li][k];
                let (e,Some(&bar)) = (c.edge,known.get(&c.edge)) else { continue };
                let (ed,surface) = (&self.b.edges[e.index()],&self.b.faces[fi].surface);
                let (ends,tol) = (ed.v.map(|v| self.b.vertices[v.index()]),(!poleless(surface)).then_some(ed.tol));
                let known = read.0.entry(e).or_default();
                let d = match known.iter().find(|r| r.of(ed,ends,tol,surface,&c.pcurve)) {
                    Some(r) => r.gap,
                    None => {
                        count(Count::Standings,1);
                        let gap = self.b.standing(FaceId::new(fi),c);
                        known.push(Reading {curve:ed.curve.clone(),t:ed.t,ends,tol,surface:surface.clone(),pcurve:c.pcurve.clone(),gap});
                        gap
                    }
                };
                if d > floor && d <= bar { let ed = &mut self.b.edges[e.index()]; ed.tol = ed.tol.max(d); }
            }
        }
    }

    /// Measure how far edge `e` stands from point `p` at parameter `t`, recording it if above
    /// `floor`.
    pub(crate) fn measure_edge_against_point(&mut self,e: EdgeId,t: f64,p: V,floor: f64) {
        let ed = &self.b.edges[e.index()];
        let d = distance(ed.point(t,&self.b.vertices),p);
        if d > floor { self.b.edges[e.index()].tol = self.b.edges[e.index()].tol.max(d); }
    }

    /// Measure tolerances for a STEP-read solid: pole vertex reaches, two passes of
    /// `measure_tolerances` (so inverse pcurve pole endings settle with vertex tolerances), and
    /// `1 + 1e-9` spline-foot rounding slack.
    pub(crate) fn measure_step_tolerances(&mut self,size: f64) {
        let pole = 1e-7*(1.+size);
        let mut at_poles = Vec::new();
        for f in &self.b.faces {
            let ends: Vec<([Uv;2],[VertexId;2])> = f.loops.iter().flatten().map(|c| (self.b.uv_ends(f,c),self.b.ends(c))).collect();
            for &(uvs,vs) in &ends {
                for (k,uv) in uvs.into_iter().enumerate() {
                    let Some(along) = pole_at(&f.surface,uv,pole) else { continue };
                    let (_,su,sv) = f.surface.d1(uv);
                    let v = vs[k];
                    let off = ends.iter().flat_map(|&(e,w)| [(w[0],e[0]),(w[1],e[1])])
                        .filter(|&(w,_)| w == v).map(|(_,uv)| distance(f.surface.point(uv),self.b.vertices[v.index()].p)).fold(0.,f64::max);
                    at_poles.push((v,(std::f64::consts::PI*norm([su,sv][along])).max(2.*off)*(1.+1e-9)));
                }
            }
        }
        for (v,d) in at_poles { self.b.vertices[v.index()].tol = self.b.vertices[v.index()].tol.max(d); }
        self.close_poles();
        self.measure_tolerances();
        self.measure_tolerances();
        for e in &mut self.b.edges { e.tol *= 1.+super::FOOT_ROUNDING; }
    }

    /// Drop every unused edge and vertex, renumbering the rest in place.
    pub fn compacted(&mut self) {
        let b = std::mem::take(&mut self.b);
        self.b = b.compacted();
        self.recount();
    }

    /// Finish editing and return the [`Brep`] unchecked: the exit for open sheets and working
    /// boundaries. A solid is finished by `finish_checked`, or certified on the counts kept here
    /// (`certify_single_shell`, the kernel's `query::certify_shells`), which leave an open or
    /// non-manifold boundary uncertified.
    pub fn finish(mut self) -> Brep { self.b.settle(); self.b }

    /// Validate all topological and geometric invariants at `tol` and return the finished solid
    /// [`Brep`]: the use counts kept here first (`check_topology`), then the geometry (`check`).
    pub fn finish_checked(self,tol: f64) -> Result<Brep,KernelError> {
        self.check_topology()?;
        self.b.check(tol)?;
        Ok(self.finish())
    }

    /// Internal deserialization hook for exact bit-for-bit debug dump replay (`swept::dump`).
    pub(crate) fn from_dump(vertices: Vec<(V,f64)>,edges: Vec<(EdgeCurve,[f64;2],[u32;2],f64)>,faces: Vec<Face>) -> Brep {
        let vertices = vertices.into_iter().map(|(p,tol)| Vertex {p,tol}).collect();
        let edges = edges.into_iter().map(|(curve,t,v,tol)| Edge {curve,t,v:v.map(VertexId),tol}).collect();
        Brep {vertices,edges,faces,given:Vec::new(),shells:Vec::new(),lumps:Vec::new(),history:Vec::new(),uses:std::sync::OnceLock::new(),nets:Default::default(),rolls:Default::default(),boxed:Some(Default::default())}
    }
}
