//! An indexed solid built from one sector by identity (phase 2 of docs/rust-kernel-plan.md): the
//! sector turned into every copy about its axis, its two sides — one face, and the same face turned
//! a pitch on — left out, and the pieces of one surface that meet across a side made one face. A face
//! of revolution about the axis keeps the sector's surface in every copy, its pcurves moved along `u`
//! by the turn, so the pieces of a blank face continue one another's parameters; a piece meeting both
//! sides closes round the axis into a ring, whose last junction is kept as its seam (one edge, used
//! twice, its pcurves a period apart). A plane square to the axis (a spur gear's cap) is kept by the
//! turn too: its pieces' pcurves turn about the axis's foot in its parameters, and a ring of it is an
//! annulus, its junctions all left out. Nothing is intersected or sewn: every vertex on the far side is
//! the near side's turned, matched once in the sector, and every other point is the sector's turned.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Curve,Rigid,Surface,Uv,V};
use super::topo::{Brep,Coedge,EdgeCurve,EdgeId,Face,Pcurve,VertexId};
use crate::util::space::{cross,distance,norm,sub};
use std::f64::consts::TAU;
use std::sync::Arc;

/// What the pattern found in the sector and built.
#[derive(Clone,Debug)]
pub struct Built {
    pub solid: Brep,
    /// The sector's faces that are its sides (the near one, then the far: the near turned by `step`).
    pub sides: [usize;2],
    /// The turn from one copy to the next (radians, about `axis`).
    pub step: f64,
    /// The furthest a far side's vertex is from its near partner turned.
    pub matched: f64,
    /// The copy each face of `solid` is of (the first piece's, where a face the turn keeps joins
    /// several copies').
    copies: Vec<usize>,
    /// What the copies are made of, for their mesh: the sector, the axis, the copies, and each far
    /// vertex's and far edge's near partner.
    sector: Brep,
    o: V,
    a: V,
    count: usize,
    partner: Vec<Option<u32>>,
    edge_partner: Vec<Option<(u32,bool)>>,
}

impl Built {
    /// The sector the copies are made of: the faces `mesh`'s triangles say they are of.
    pub fn sector(&self) -> &Brep { &self.sector }
    /// The solid's faces named anew: `name` given each one's copy (`0..count`, copy `k` the sector
    /// turned by `step·k`) and its name, the sector's own, which every copy is made with.
    pub fn rename(&mut self,mut name: impl FnMut(usize,&mut super::topo::FaceOrigin)) {
        let copies = &self.copies;
        self.solid.rename_faces(|i,n| name(copies[i.index()],n));
    }
    /// The turn by `angle` (radians) about the pattern's axis: by `step·k`, the sector onto copy `k`.
    pub fn turn(&self,angle: f64) -> Rigid { Rigid::turn(self.o,self.a,angle) }
    /// The pattern carried by the rigid motion `m`: its solid, its sector and its axis moved, its
    /// copies and their partners as they were (a placed body's, #619).
    pub fn moved(&self,m: &Rigid) -> Built {
        Built {solid:self.solid.moved(m),sides:self.sides,step:self.step,matched:self.matched,copies:self.copies.clone(),sector:self.sector.moved(m),
            o:m.point(self.o),a:m.vector(self.a),count:self.count,partner:self.partner.clone(),edge_partner:self.edge_partner.clone()}
    }
    /// The solid's mesh within `bar` (`mesh::mesh`), made as the sector's — its sides left out, its far
    /// side sampled as its near side turned — turned into every copy, the copies sharing their seam
    /// points by index: the same in every copy to the turn's rounding, as the solid is.
    pub fn mesh(&self,bar: f64,angular: f64) -> Result<super::mesh::Mesh,KernelError> {
        let turned = super::mesh::Turned {turn:Rigid::turn(self.o,self.a,self.step),vertex:&self.partner,edge:&self.edge_partner};
        let (one,alias) = super::mesh::mesh_with(&self.sector,bar,angular,&|f| f != self.sides[0] && f != self.sides[1],Some(&turned))?;
        let (n,l) = (self.count,one.pts.len());
        // a point of copy k is copy k's, or (standing for a near point) copy k + 1's
        let id = |k: usize,x: u32| match alias[x as usize] { Some(w) => ((k+1)%n)*l+w as usize,None => k*l+x as usize };
        let mut used = vec![false;n*l];
        let mut tris = Vec::with_capacity(n*one.tris.len());
        for k in 0..n { for t in &one.tris { let g = t.map(|x| id(k,x)); for &x in &g { used[x] = true; } tris.push(g); } }
        let mut renum = vec![u32::MAX;n*l];
        let mut pts = Vec::new();
        for k in 0..n {
            let turn = Rigid::turn(self.o,self.a,self.step*k as f64);
            for x in 0..l { if used[k*l+x] { renum[k*l+x] = pts.len() as u32; pts.push(turn.point(one.pts[x])); } }
        }
        let of = (0..n).flat_map(|_| one.of.iter().copied()).collect();
        Ok(super::mesh::Mesh {pts,tris:tris.into_iter().map(|t| t.map(|x| renum[x])).collect(),of,sag:one.sag,turned:one.turned*n})
    }
}

/// How a face's surface is kept by the turn about the axis: a surface of revolution about it (its
/// parameters move along `u`), a plane square to it (its parameters turn about the axis's foot,
/// counter-clockwise where the plane's normal is the axis's), or not (each copy its own surface).
#[derive(Clone,Copy,Debug,PartialEq)]
enum Kept { Revolved,Flat { foot: Uv,sense: f64 },No }

impl Kept {
    /// How surface `s` is kept by turns about the line through `o` along the unit `a`.
    fn of(s: &Surface,o: V,a: V,tol: f64) -> Kept {
        let f = s.frame();
        if !cross(f.z,a).iter().all(|c| c.abs() <= 1e-12) { return Kept::No }
        match s {
            // a revolution of a curve about the axis too (#196: the end relief's conic turned)
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..)
                | Surface::Revolution(..) if norm(cross(sub(f.o,o),a)) <= tol => Kept::Revolved,
            Surface::Plane(f) => { let l = f.local(o); Kept::Flat {foot:[l[0],l[1]],sense:crate::util::space::dot(f.z,a).signum()} }
            _ => Kept::No,
        }
    }
    fn kept(self) -> bool { self != Kept::No }
}

/// **Whether every turn about the line through `o` along the unit `a` keeps `b`** (`Kept::of`, what
/// a pattern joins across its sides): each face of revolution about the line, or a plane square to it.
pub(crate) fn kept_by_turns(b: &Brep,o: V,a: V,tol: f64) -> bool {
    let tol = tol.max(1e-9*(1.+b.size()));
    b.faces().iter().all(|f| Kept::of(&f.surface,o,a,tol).kept())
}

/// The shift along `u` that turning surface `s` (of revolution about the axis) by `angle` makes:
/// `+angle` or `-angle`, read off one of its points.
fn shift(s: &Surface,turn: &Rigid,angle: f64,uv: Uv,tol: f64) -> Result<f64,KernelError> {
    let p = turn.point(s.point(uv));
    for sign in [1.,-1.] {
        if distance(s.point([uv[0]+sign*angle,uv[1]]),p) <= tol { return Ok(sign*angle) }
    }
    Err(KernelError::failed(format!("a {} about the axis does not turn along its own u",s.kind())))
}

/// A pcurve moved by a rigid map of the parameters (`z` 0).
fn moved_pcurve(p: &Pcurve,m: &Rigid) -> Pcurve {
    let at = |uv: Uv| { let q = m.point([uv[0],uv[1],0.]); [q[0],q[1]] };
    match p {
        Pcurve::Line {a,b} => Pcurve::Line {a:at(*a),b:at(*b)},
        Pcurve::Inverse {a,b} => Pcurve::Inverse {a:at(*a),b:at(*b)},
        Pcurve::Curve(c) => Pcurve::Curve(Arc::new(c.moved(m))),
    }
}

/// Whether two faces lie on one surface: the same kind, frame and numbers.
fn same_surface(a: &Surface,b: &Surface) -> bool {
    a.kind() == b.kind() && super::geom::written(a) == super::geom::written(b)
}

/// **A sector with no seam of its blank's across it**: each two of its faces of revolution about the
/// axis that are pieces of one named face, along an edge between them, made one, their pcurves on one
/// branch of `u`, and the edges their seam cut whole again (`boolean::rejoined`); none where there are
/// no such two. A tube cut into a sector is parted along the line its own wall starts at, wherever that
/// falls; and where the sector leans across that line, its near side meets it at one height and its far
/// side at another, a vertex with no partner on either. A face that closes round the axis keeps its seam:
/// the two sides of it are a period apart.
fn unseamed(b: &Brep,o: V,a: V,tol: f64) -> Result<Option<Brep>,KernelError> {
    let faces = b.faces();
    // each face's piece it is walked from, and its whole periods from that one's branch of `u`
    let mut of: Vec<(usize,f64)> = (0..faces.len()).map(|f| (f,0.)).collect();
    let mut across: Vec<Vec<(usize,f64,EdgeId)>> = vec![Vec::new();faces.len()];
    for e in b.edge_ids() {
        let &[x,y] = b.edge_uses(e) else { continue };
        let (f,g) = (&faces[x.face.index()],&faces[y.face.index()]);
        if x.face == y.face || f.reversed != g.reversed || f.name != g.name || !same_surface(&f.surface,&g.surface)
            || Kept::of(&f.surface,o,a,tol) != Kept::Revolved { continue }
        let edge = &b[e];
        let at = |f: &Face,l: usize,k: usize| f.loops[l][k].pcurve.at((edge.t[0]+edge.t[1])/2.,edge,&f.surface,b.vertices())[0];
        let turns = ((at(f,x.lp,x.at)-at(g,y.lp,y.at))/TAU).round();
        across[x.face.index()].push((y.face.index(),turns,e));
        across[y.face.index()].push((x.face.index(),-turns,e));
    }
    let mut gone = vec![false;b.edges().len()];
    let mut seen = vec![false;faces.len()];
    for f in 0..faces.len() {
        if std::mem::replace(&mut seen[f],true) { continue }
        let mut walk = vec![f];
        while let Some(x) = walk.pop() {
            for &(y,turns,e) in &across[x] {
                let there = of[x].1+turns;
                if !std::mem::replace(&mut seen[y],true) { of[y] = (f,there); walk.push(y); }
                if of[y] == (f,there) { gone[e.index()] = true; }
            }
        }
    }
    if !gone.contains(&true) { return Ok(None) }
    let mut out = Vec::new();
    for (f,face) in faces.iter().enumerate() {
        if of[f].0 != f { continue }
        let pieces: Vec<usize> = (f..faces.len()).filter(|&g| of[g].0 == f).collect();
        if pieces.len() == 1 { out.push(face.clone()); continue }
        let uses = pieces.iter().flat_map(|&g| {
            let mut m = Rigid::identity();
            m.t[0] = of[g].1*TAU;
            faces[g].loops.iter().flatten().filter(|c| !gone[c.edge.index()]).map(move |c| Coedge {pcurve:moved_pcurve(&c.pcurve,&m),..c.clone()})
        }).collect();
        out.push(Face {loops:loops_of(uses,b,&face.surface)?,..face.clone()});
    }
    let mut ed = b.clone().edit();
    ed.replace_faces(out);
    ed.compacted();
    Ok(Some(super::boolean::rejoined(ed.finish())))
}

/// The indexed solid of `count` copies of `sector` turned about the line through `o` along `axis`,
/// its two sides found as the one pair of faces (not of revolution about the axis) one of which,
/// turned a pitch either way, lies on the other within `tol`; vertices matched across a side within
/// `tol` too.
pub fn pattern(sector: &Brep,o: V,axis: V,count: usize,tol: f64) -> Result<Built,KernelError> {
    let start = crate::util::clock::Instant::now();
    if count < 2 { return Err(KernelError::failed("a pattern needs at least two copies")) }
    let a = { let l = norm(axis); [axis[0]/l,axis[1]/l,axis[2]/l] };
    let pitch = TAU/count as f64;
    // (its faces a blank's own seam parts made one first)
    let whole = unseamed(sector,o,a,tol)?;
    let sector = whole.as_ref().unwrap_or(sector);
    let faces = sector.faces();
    let kept: Vec<Kept> = faces.iter().map(|f| Kept::of(&f.surface,o,a,tol)).collect();
    let revolved: Vec<bool> = kept.iter().map(|k| *k == Kept::Revolved).collect();
    // the sides: a face whose points, turned a pitch, lie on another face's surface
    let samples = |f: &Face| -> Vec<V> {
        let uvs: Vec<Uv> = f.loops.iter().flatten().map(|c| { let e = &sector.edges()[c.edge.index()];
            c.pcurve.at((e.t[0]+e.t[1])/2.,e,&f.surface,sector.vertices()) }).collect();
        uvs.into_iter().map(|uv| f.surface.point(uv)).collect()
    };
    let mut sides = None;
    'find: for i in 0..faces.len() { if kept[i].kept() { continue }
        for j in 0..faces.len() { if j == i || kept[j].kept() { continue }
            for sign in [1.,-1.] {
                let turn = Rigid::turn(o,a,sign*pitch);
                let lands = samples(&faces[i]).iter().all(|&p| { let q = turn.point(p);
                    distance(faces[j].surface.point(faces[j].surface.inverse(q)),q) <= tol });
                if lands { sides = Some(([i,j],sign*pitch)); break 'find }
            }
        }
    }
    let Some((sides,step)) = sides else { return Err(KernelError::failed("the sector has no pair of sides, one the other turned a pitch")) };
    let turn = |k: usize| Rigid::turn(o,a,step*k as f64);
    // each side's edges and vertices
    let side_edges = |s: usize| -> Vec<EdgeId> { let mut v: Vec<EdgeId> = faces[s].loops.iter().flatten().map(|c| c.edge).collect(); v.sort(); v.dedup(); v };
    let (near_edges,far_edges) = (side_edges(sides[0]),side_edges(sides[1]));
    let vertices_of = |es: &[EdgeId]| -> Vec<VertexId> { let mut v: Vec<VertexId> = es.iter().flat_map(|&e| sector[e].v).collect(); v.sort(); v.dedup(); v };
    let (near_vs,far_vs) = (vertices_of(&near_edges),vertices_of(&far_edges));
    // **what the two sides share** — the axis, where a sector through it has its sides meet — is
    // the turn's own: left out with the sides, as every copy's is, no vertex of it partnered and
    // no face joined across it (a solid disc's pie slice: its caps' pieces close into whole discs)
    let far_vs: Vec<VertexId> = far_vs.into_iter().filter(|v| near_vs.binary_search(v).is_err()).collect();
    let joined: Vec<EdgeId> = far_edges.iter().copied().filter(|e| near_edges.binary_search(e).is_err()).collect();
    // a far vertex is a near one turned a step
    let one = turn(1);
    let mut partner = vec![None;sector.vertices().len()];
    let mut matched: f64 = 0.;
    for &v in &far_vs {
        let p = sector[v].p;
        let (d,w) = near_vs.iter().map(|&w| (distance(one.point(sector[w].p),p),w)).min_by(|x,y| x.0.total_cmp(&y.0))
            .ok_or_else(|| KernelError::failed("a side without vertices"))?;
        if d > tol { return Err(KernelError::failed(format!("a vertex of the far side is {d:e} from every near one turned"))) }
        partner[v.index()] = Some(w.raw());
        matched = matched.max(d);
    }
    // a far edge is a near one turned: by its ends, and its middle where two share them
    let mut edge_partner = vec![None;sector.edges().len()];
    // (a vertex on both sides, the axis's, is its own partner: the turn keeps it)
    let to = |v: VertexId| if near_vs.binary_search(&v).is_ok() && partner[v.index()].is_none() { Some(v) } else { partner[v.index()].map(VertexId) };
    for &e in &joined {
        let ef = &sector[e];
        let m = ef.point((ef.t[0]+ef.t[1])/2.,sector.vertices());
        let found = near_edges.iter().copied().filter_map(|n| {
            let en = &sector[n];
            let ends = en.v.map(Some);
            let same = ends == [to(ef.v[0]),to(ef.v[1])];
            let other = ends == [to(ef.v[1]),to(ef.v[0])];
            if !same && !other { return None }
            let d = distance(one.point(en.point((en.t[0]+en.t[1])/2.,sector.vertices())),m);
            Some((d,n,same))
        }).min_by(|x,y| x.0.total_cmp(&y.0)).ok_or_else(|| KernelError::failed("an edge of the far side is no near one turned"))?;
        edge_partner[e.index()] = Some((found.1.raw(),found.2));
    }
    // the face across each side edge, and which pieces are one face: copy k's piece across the far
    // side and copy k + 1's across the near, where both lie on one surface the turn keeps
    let across = |e: EdgeId,side: usize| -> Result<usize,KernelError> {
        let mut by = faces.iter().enumerate().filter(|&(fi,f)| fi != side && f.loops.iter().flatten().any(|c| c.edge == e)).map(|(fi,_)| fi);
        by.next().ok_or_else(|| KernelError::failed("a side edge with no face across it"))
    };
    let node = |k: usize,f: usize| k*faces.len()+f;
    let mut parent: Vec<usize> = (0..count*faces.len()).collect();
    fn root(p: &mut [usize],mut x: usize) -> usize { while p[x] != x { p[x] = p[p[x]]; x = p[x]; } x }
    let mut ring = vec![false;faces.len()];
    // the joins between pieces of a face that does not close round the axis (copy k's to copy k + 1's)
    let mut links: Vec<((usize,usize),(usize,usize))> = Vec::new();
    // **a side edge kept** (`split`, by the near edge and its far partner): where the pieces across
    // it are no pieces of one surface the turn keeps — a sheet of a sweep running across the side
    // (the helicon's tooth spaces, curved across the ring) — they stay two faces, copy k's piece and
    // copy k + 1's meeting along copy k + 1's near edge, the far one standing for it
    let mut split = vec![false;sector.edges().len()];
    for &e in &joined {
        let (n,_) = edge_partner[e.index()].unwrap();
        let (fa,fb) = (across(e,sides[1])?,across(EdgeId(n),sides[0])?);
        if !(kept[fa].kept() && kept[fa] == kept[fb] && same_surface(&faces[fa].surface,&faces[fb].surface)
            && faces[fa].reversed == faces[fb].reversed) {
            split[e.index()] = true;
            split[n as usize] = true;
            continue
        }
        if fa == fb { ring[fa] = true; }
        for k in 0..count {
            let (x,y) = (root(&mut parent,node(k,fa)),root(&mut parent,node((k+1)%count,fb)));
            parent[x] = y;
            if fa != fb { links.push(((k,fa),((k+1)%count,fb))); }
        }
    }
    // each face of revolution's parameters within half a turn of the sector's middle (a kernel keeps
    // each face's in a period of its own choosing): the pieces of one face in neighbouring copies
    // then continue one another's, where a piece a period away would meet its neighbour on pcurves a
    // period apart
    let (lo,hi) = sector.bounds();
    let middle = [(lo[0]+hi[0])/2.,(lo[1]+hi[1])/2.,(lo[2]+hi[2])/2.];
    let home: Vec<f64> = faces.iter().enumerate().map(|(fi,f)| {
        if !revolved[fi] { return 0. }
        let uc = f.surface.inverse(middle)[0];
        let us: Vec<f64> = f.loops.iter().flatten().map(|c| { let e = &sector.edges()[c.edge.index()];
            c.pcurve.at((e.t[0]+e.t[1])/2.,e,&f.surface,sector.vertices())[0] }).collect();
        let (u0,u1) = us.iter().fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),&u| (l.min(u),h.max(u)));
        -((((u0+u1)/2.)-uc)/TAU).round()*TAU
    }).collect();
    // the turn's shift along u of each face of revolution
    let size = sector.size();
    let du: Vec<f64> = faces.iter().enumerate().map(|(fi,f)| -> Result<f64,KernelError> {
        if !revolved[fi] { return Ok(0.) }
        let c = &f.loops[0][0];
        let e = &sector.edges()[c.edge.index()];
        shift(&f.surface,&one,step,c.pcurve.at(e.t[0],e,&f.surface,sector.vertices()),tol.max(1e-9*(1.+size)))
    }).collect::<Result<_,_>>()?;

    // each sheet cut to its face's parameter box (a hundredth of it about it): the sector's sheet is
    // fitted wider than the face, and every copy would carry all of it into a file
    let surfaces: Vec<Surface> = faces.iter().map(|f| match &f.surface {
        Surface::BSpline(fr,net) => {
            let (mut lo,mut hi) = ([f64::INFINITY;2],[f64::NEG_INFINITY;2]);
            for c in f.loops.iter().flatten() {
                let e = &sector.edges()[c.edge.index()];
                let mut ts: Vec<f64> = (0..=64).map(|i| e.t[0]+(e.t[1]-e.t[0])*i as f64/64.).collect();
                if let Pcurve::Curve(pc) = &c.pcurve {
                    let mut cuts = vec![e.t[0]]; cuts.extend(pc.breaks(e.t)); cuts.push(e.t[1]);
                    for w in cuts.windows(2) { ts.extend((1..8).map(|i| w[0]+(w[1]-w[0])*i as f64/8.)); }
                }
                for t in ts { let p = c.pcurve.at(t,e,&f.surface,sector.vertices()); for k in 0..2 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); } }
            }
            let m = [(hi[0]-lo[0])*0.01,(hi[1]-lo[1])*0.01];
            Surface::BSpline(*fr,Arc::new(net.segment([lo[0]-m[0],hi[0]+m[0]],[lo[1]-m[1],hi[1]+m[1]])))
        }
        s => s.clone(),
    }).collect();

    // and each spline the sector cut short to its edge's stretch: the edge between two faces of one
    // sheet is drawn along the whole of the sheet, past what is left of it
    let curves: Vec<EdgeCurve> = sector.edges().iter().map(|e| match &e.curve {
        EdgeCurve::Curve(Curve::BSpline(c)) if { let [a,b] = c.domain(); e.t[1]-e.t[0] < 0.99*(b-a) } =>
            EdgeCurve::Curve(Curve::BSpline(Arc::new(c.segment(e.t)))),
        c => c.clone(),
    }).collect();

    let mut out = Brep::editor();
    // the vertices: every copy's, a far side's being the next copy's near one
    let mut vid = vec![VertexId(u32::MAX);count*sector.vertices().len()];
    for k in 0..count { for (v,p) in sector.vertices().iter().enumerate() {
        if partner[v].is_none() { vid[k*sector.vertices().len()+v] = out.vertex(turn(k).point(p.p)); }
    } }
    for k in 0..count { for v in 0..sector.vertices().len() {
        if let Some(w) = partner[v] { vid[k*sector.vertices().len()+v] = vid[((k+1)%count)*sector.vertices().len()+w as usize]; }
    } }
    let vertex = |k: usize,v: VertexId| vid[k*sector.vertices().len()+v.index()];
    // the edges: every copy's but the sides', and a ring's seam: its junction between the last copy
    // and the first, copy 0's near side edge
    let side_of = |e: EdgeId| near_edges.binary_search(&e).is_ok() || far_edges.binary_search(&e).is_ok();
    let mut eid = vec![EdgeId(u32::MAX);count*sector.edges().len()];
    for k in 0..count { for (e,edge) in sector.edges().iter().enumerate() {
        let e_id = EdgeId::new(e);
        let near = near_edges.binary_search(&e_id).is_ok();
        if side_of(e_id) && !(near && split[e]) && !(near && k == 0 && { let f = across(e_id,sides[0])?; ring[f] && revolved[f] }) { continue }
        let curve = match &curves[e] { EdgeCurve::Curve(c) => EdgeCurve::Curve(c.moved(&turn(k))),EdgeCurve::Degenerate => EdgeCurve::Degenerate };
        eid[k*sector.edges().len()+e] = out.edge(curve,edge.t,edge.v.map(|v| vertex(k,v)));
    } }
    // the faces: one a group of pieces
    let mut groups: std::collections::BTreeMap<usize,Vec<(usize,usize)>> = std::collections::BTreeMap::new();
    for k in 0..count { for f in 0..faces.len() { if f == sides[0] || f == sides[1] { continue }
        let r = root(&mut parent,node(k,f));
        groups.entry(r).or_default().push((k,f));
    } }
    let mut copies = Vec::with_capacity(groups.len());
    for members in groups.values() {
        let (k0,f0) = members[0];
        let first = &faces[f0];
        let surface = if kept[f0].kept() { surfaces[f0].clone() } else { surfaces[f0].moved(&turn(k0)) };
        // each piece's place along the face: its copy, but for a face that does not close round the
        // axis, one more than the piece it continues (so a face across the last copy and the first
        // reads its first copy's piece a period on)
        let mut place: std::collections::BTreeMap<(usize,usize),i64> = std::collections::BTreeMap::new();
        place.insert(members[0],members[0].0 as i64);
        if !ring[f0] {
            loop {
                let mut grew = false;
                for &(x,y) in &links {
                    match (place.get(&x).copied(),place.get(&y).copied()) {
                        (Some(i),None) => { place.insert(y,i+1); grew = true; }
                        (None,Some(i)) => { place.insert(x,i-1); grew = true; }
                        _ => {}
                    }
                }
                if !grew { break }
            }
        }
        // a piece's parameters at its place: moved along u by its copies' turns (revolved), turned
        // about the axis's foot (flat), or its own (a face of one copy)
        let moved = |f: usize,place: f64| -> Rigid { match kept[f] {
            Kept::Revolved => Rigid {t:[home[f]+place*du[f],0.,0.],..Rigid::identity()},
            Kept::Flat {foot,sense} => Rigid::turn([foot[0],foot[1],0.],[0.,0.,1.],sense*step*place),
            Kept::No => Rigid::identity(),
        } };
        let mut uses = Vec::new();
        for &(k,f) in members {
            for c in faces[f].loops.iter().flatten() {
                let at = moved(f,(if ring[f] { k as i64 } else { place[&(k,f)] }) as f64);
                // a flat ring is an annulus: its junctions are all left out, no seam kept
                let seam = ring[f] && revolved[f];
                let (edge,reversed,pcurve) = if split[c.edge.index()] && far_edges.binary_search(&c.edge).is_ok() {
                    // (a kept side edge's far use: the next copy's near edge, its parameters inverted
                    // onto this piece's surface between its ends')
                    let (n,same) = edge_partner[c.edge.index()].unwrap();
                    let e = &sector.edges()[c.edge.index()];
                    let moved_use = moved_pcurve(&c.pcurve,&at);
                    let ends = e.t.map(|t| moved_use.at(t,e,&faces[f].surface,sector.vertices()));
                    let [a,b] = if same { ends } else { [ends[1],ends[0]] };
                    (eid[((k+1)%count)*sector.edges().len()+n as usize],if same { c.reversed } else { !c.reversed },Pcurve::Inverse {a,b})
                } else if split[c.edge.index()] {
                    (eid[k*sector.edges().len()+c.edge.index()],c.reversed,moved_pcurve(&c.pcurve,&at))
                } else if far_edges.binary_search(&c.edge).is_ok() {
                    // the far side: a ring's last junction is its seam, copy 0's near edge, read a period on
                    if !(seam && k == count-1) { continue }
                    let (n,same) = edge_partner[c.edge.index()].unwrap();
                    let n = EdgeId(n);
                    let near_use = faces[f].loops.iter().flatten().find(|u| u.edge == n).ok_or_else(|| KernelError::failed("a ring's piece without its near edge"))?;
                    (eid[n.index()],if same { c.reversed } else { !c.reversed },moved_pcurve(&near_use.pcurve,&moved(f,count as f64)))
                } else if near_edges.binary_search(&c.edge).is_ok() {
                    if !(seam && k == 0) { continue }
                    (eid[c.edge.index()],c.reversed,moved_pcurve(&c.pcurve,&moved(f,0.)))
                } else {
                    (eid[k*sector.edges().len()+c.edge.index()],c.reversed,moved_pcurve(&c.pcurve,&at))
                };
                uses.push(Coedge {edge,reversed,pcurve});
            }
        }
        let loops = loops_of(uses,out.as_brep(),&surface)?;
        out.face(Face {surface,reversed:first.reversed,loops,name:first.name.clone()});
        copies.push(k0);
    }
    // vertices no edge uses (a side's own) left out
    out.compacted();
    let clock = crate::util::clock::Instant::now();
    out.measure_tolerances();
    if crate::timing() { eprintln!("pattern: built in {:?}, its tolerances measured in {:?}",start.elapsed(),clock.elapsed()) }
    Ok(Built {solid:out.finish(),sides,step,matched,copies,sector:sector.clone(),o,a,count,partner,edge_partner})
}

/// A face's uses walked into closed loops: each the next whose start is the last one's end vertex,
/// nearest it in the face's parameters, a loop closing where its first use is the nearest; the loop
/// enclosing the most of the face's parameters first.
fn loops_of(mut left: Vec<Coedge>,b: &Brep,s: &Surface) -> Result<Vec<Vec<Coedge>>,KernelError> {
    let ends = |c: &Coedge| {
        let e = &b.edges()[c.edge.index()];
        let (t0,t1) = if c.reversed { (e.t[1],e.t[0]) } else { (e.t[0],e.t[1]) };
        let (v0,v1) = if c.reversed { (e.v[1],e.v[0]) } else { (e.v[0],e.v[1]) };
        ((v0,c.pcurve.at(t0,e,s,b.vertices())),(v1,c.pcurve.at(t1,e,s,b.vertices())))
    };
    let gap = |p: Uv,q: Uv| (p[0]-q[0]).dhypot(p[1]-q[1]);
    let mut loops = Vec::new();
    while !left.is_empty() {
        let mut walk = vec![left.remove(0)];
        let start = ends(&walk[0]).0;
        loop {
            let (v,uv) = ends(walk.last().unwrap()).1;
            let best = (0..left.len()).filter(|&i| ends(&left[i]).0.0 == v).min_by(|&i,&j| gap(ends(&left[i]).0.1,uv).total_cmp(&gap(ends(&left[j]).0.1,uv)));
            let closes = v == start.0;
            match best {
                Some(i) if !closes || gap(ends(&left[i]).0.1,uv) < gap(start.1,uv) => walk.push(left.remove(i)),
                _ if closes => break,
                _ => return Err(KernelError::failed("a face's uses do not walk into closed loops")),
            }
        }
        loops.push(walk);
    }
    // the outer loop first: the one with the greatest area in the parameters
    let area = |l: &Vec<Coedge>| crate::topo::green_area(l.len(),&|i| l[i].pcurve.straight(&b.edges()[l[i].edge.index()],s),&|i,j,n| {
        let (c,e) = (&l[i],&b.edges()[l[i].edge.index()]);
        let k = if c.reversed { n-j } else { j };
        c.pcurve.at(e.t[0]+(e.t[1]-e.t[0])*k as f64/n as f64,e,s,b.vertices())
    }).abs();
    loops.sort_by(|x,y| area(y).total_cmp(&area(x)));
    Ok(loops)
}
