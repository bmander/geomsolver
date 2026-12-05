//! **Shells and lumps of a [`Brep`]** (#1081): connected components of faces by shared edges
//! (`Shell`), nested into outward solids and their inner voids (`Lump`).
use super::{Brep,FaceId,ShellId};
use crate::KernelError;

/// A connected component of faces sharing edges, with its orientation: `true` for an outer solid
/// shell (outward-facing), `false` for a cavity/void shell (inward-facing).
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Shell {
    pub faces: Vec<FaceId>,
    pub outward: bool,
}

/// One solid lump: its outward outer shell and any inward void shells directly nested inside it
/// (indices into [`Brep::shells`]).
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Lump {
    pub outer: ShellId,
    pub voids: Vec<ShellId>,
}

/// A boundary's faces' connected components by the edges they share, numbered as first seen so
/// that the shells stand in the order of their first faces and each shell's faces stay in their
/// order in `b.faces()`.
pub(crate) fn connected_shells(b: &Brep) -> Vec<Vec<FaceId>> {
    let mut joined = crate::util::union_find::UnionFind::new(b.faces.len());
    let mut user = vec![usize::MAX;b.edges.len()];
    for (fi,f) in b.faces.iter().enumerate() {
        for c in f.loops.iter().flatten() {
            let e = c.edge.index();
            if user[e] == usize::MAX { user[e] = fi } else { joined.union(user[e],fi) }
        }
    }
    let (label,n) = joined.labels();
    let mut shells: Vec<Vec<FaceId>> = vec![Vec::new();n];
    for (fi,&l) in label.iter().enumerate() { shells[l].push(FaceId::new(fi)); }
    shells
}

/// Verify that `shells` and `lumps` partition all faces of `b` consistently and nest outward
/// shells with inward voids: refused, naming the first way they do not.
pub(crate) fn verify_shells(b: &Brep,shells: &[Shell],lumps: &[Lump]) -> Result<(),KernelError> {
    let fail = |m: String| Err(KernelError::failed(m));
    let nf = b.faces.len();
    let mut seen_face = vec![false;nf];
    for (si,s) in shells.iter().enumerate() {
        if s.faces.is_empty() { return fail(format!("shell {si} has no faces")) }
        for &fi in &s.faces {
            if fi.index() >= nf { return fail(format!("shell {si}: face {fi} out of range ({nf})")) }
            if seen_face[fi.index()] { return fail(format!("face {fi} appears in more than one shell")) }
            seen_face[fi.index()] = true;
        }
    }
    if !seen_face.iter().all(|&x| x) { return fail(format!("shells do not cover all {nf} faces")) }
    let ns = shells.len();
    let mut placed = vec![false;ns];
    for (li,l) in lumps.iter().enumerate() {
        if l.outer.index() >= ns { return fail(format!("lump {li}: outer shell {} out of range ({ns})",l.outer)) }
        if !shells[l.outer.index()].outward { return fail(format!("lump {li}: outer shell {} is not outward",l.outer)) }
        if placed[l.outer.index()] { return fail(format!("shell {} placed in more than one lump",l.outer)) }
        placed[l.outer.index()] = true;
        for &v in &l.voids {
            if v.index() >= ns { return fail(format!("lump {li}: void shell {v} out of range ({ns})")) }
            if shells[v.index()].outward { return fail(format!("lump {li}: void shell {v} is outward")) }
            if placed[v.index()] { return fail(format!("shell {v} placed in more than one lump")) }
            placed[v.index()] = true;
        }
    }
    if !placed.iter().all(|&x| x) { return fail(format!("lumps do not place all {ns} shells")) }
    Ok(())
}
