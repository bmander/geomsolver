//! **Shells and lumps of a [`Brep`]** (#1081): connected components of faces by shared edges
//! (`Shell`), nested into outward solids and their inner voids (`Lump`).
use super::{Brep,FaceId,ShellId};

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
/// shells with inward voids.
pub(crate) fn verify_shells(b: &Brep,shells: &[Shell],lumps: &[Lump]) {
    let nf = b.faces.len();
    let mut seen_face = vec![false;nf];
    for (si,s) in shells.iter().enumerate() {
        assert!(!s.faces.is_empty(),"shell {si} has no faces");
        for &fi in &s.faces {
            assert!(fi.index() < nf,"shell {si}: face {fi} out of range ({nf})");
            assert!(!seen_face[fi.index()],"face {fi} appears in more than one shell");
            seen_face[fi.index()] = true;
        }
    }
    assert!(seen_face.iter().all(|&x| x),"shells do not cover all {nf} faces");
    let ns = shells.len();
    let mut placed = vec![false;ns];
    for (li,l) in lumps.iter().enumerate() {
        assert!(l.outer.index() < ns,"lump {li}: outer shell {} out of range ({ns})",l.outer);
        assert!(shells[l.outer.index()].outward,"lump {li}: outer shell {} is not outward",l.outer);
        assert!(!placed[l.outer.index()],"shell {} placed in more than one lump",l.outer);
        placed[l.outer.index()] = true;
        for &v in &l.voids {
            assert!(v.index() < ns,"lump {li}: void shell {v} out of range ({ns})");
            assert!(!shells[v.index()].outward,"lump {li}: void shell {v} is outward");
            assert!(!placed[v.index()],"shell {v} placed in more than one lump");
            placed[v.index()] = true;
        }
    }
    assert!(placed.iter().all(|&x| x),"lumps do not place all {ns} shells");
}
