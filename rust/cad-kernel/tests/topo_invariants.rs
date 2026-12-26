//! **B-rep structural invariants** (#1081): `Brep`'s fields are private behind `Editor`, edge use
//! counts and closure are maintained incrementally, certified shells and lumps travel on the B-rep,
//! per-edge adjacency is cached and invalidated on edits, typed ids separate vertex/edge/face/shell
//! tables, and face origin and derivation history are typed with no `'\u{1}'` separator.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism,sphere,square};
use cad_kernel::geom::{tolerance,Frame,Rigid};
use cad_kernel::offset::{grown,normal_sweep,shrunk,Join};
use cad_kernel::query::classify_shells;
use cad_kernel::rounds::rounded;
use cad_kernel::topo::{Brep,EdgeId,FaceId,FaceOrigin,FaceSource,ShellId,VertexId};
use cad_kernel::Kind;

#[test]
fn editor_maintains_edge_use_counts_and_closure() {
    let b = block([0.,0.,0.],[10.,8.,6.]).unwrap();
    let mut ed = b.edit();
    assert!(ed.is_closed());
    assert!(ed.check_topology().is_ok());
    for e in ed.as_brep().edge_ids() {
        assert_eq!(ed.edge_use_count(e),(1,1),"edge {e} should be used once each way");
    }

    // removing a face breaks closure and drops its edges' use counts
    let popped = ed.pop_face().expect("block has 6 faces");
    assert!(!ed.is_closed());
    let err = ed.check_topology().unwrap_err();
    assert_eq!(err.kind,Kind::Open);
    for c in popped.loops.iter().flatten() {
        let u = ed.edge_use_count(c.edge);
        assert_eq!(u.0+u.1,1,"removed face's edge {} should now have 1 use",c.edge);
    }

    // adding the face back restores exact (1, 1) counts and closure
    ed.face(popped);
    assert!(ed.is_closed());
    assert!(ed.check_topology().is_ok());

    // flipping one face breaks manifold orientation (uses become (2, 0) / (0, 2))
    ed.flip_face(FaceId(0));
    assert!(!ed.is_closed());
    assert_eq!(ed.check_topology().unwrap_err().kind,Kind::Open);
    ed.flip_face(FaceId(0));
    assert!(ed.is_closed());

    // vertex and edge tolerances start at 0 on exact primitives and are measured from geometry
    for v in ed.vertices() { assert_eq!(v.tol(),0.); }
    for e in ed.edges() { assert_eq!(e.tol(),0.); }
    // (a tolerance is never stated: a vertex moved off its edges' ends is measured)
    let v0 = VertexId(0);
    let p = ed[v0].point();
    ed.move_vertex(v0,[p[0]+1e-4,p[1],p[2]]);
    ed.measure_tolerances();
    assert!((ed[v0].tol()-1e-4).abs() < 1e-12);

    // the editor's counts are what `finish_checked` refuses an open boundary by
    let mut open = ed.as_brep().clone().edit();
    open.pop_face();
    assert_eq!(open.finish_checked(1e-7).unwrap_err().kind,Kind::Open);
}

/// Two balls' lens, its one rim an edge of 16°: a step off either face beside the rim is out of the
/// lens on its other side.
#[test]
fn a_lens_shaped_void_is_a_void() {
    let ball = |z: f64| sphere([0.,0.,z],[0.,0.,1.],10.).unwrap();
    let lens = combined(&ball(-9.9),&ball(9.9),Op::Common,0.).unwrap();
    let hollow = combined(&block([-5.,-5.,-5.],[5.,5.,5.]).unwrap(),&lens,Op::Cut,0.).unwrap();
    let (shells,lumps) = classify_shells(&hollow).unwrap();
    assert_eq!((shells.len(),lumps.len(),lumps[0].voids.len()),(2,1,1));
    assert!(!shells[lumps[0].voids[0].index()].outward);
    assert!(classify_shells(&lens).unwrap().0[0].outward);
}

#[test]
fn shells_and_lumps_are_kept_and_invalidated_on_edit() {
    let outer = block([0.,0.,0.],[20.,20.,20.]).unwrap();
    assert_eq!(outer.shells().len(),1);
    assert_eq!(outer.lumps().len(),1);
    assert!(outer.shells()[0].outward);
    assert!(outer.lumps()[0].voids.is_empty());
    assert_eq!(outer.shells()[0].faces.len(),6);

    // sphere and prism also carry a certified single outward shell
    let ball = sphere([0.,0.,0.],[0.,0.,1.],5.).unwrap();
    assert_eq!(ball.shells().len(),1);
    assert_eq!(ball.lumps().len(),1);
    assert!(ball.shells()[0].outward);

    // hollow block: 2 shells (1 outward, 1 void) and 1 lump with 1 void. A Boolean certifies one
    // shell on its kept counts alone; several are nested where asked (`classify_shells`, as the
    // STEP writer reads them), and kept once set
    let cavity = block([5.,5.,5.],[15.,15.,15.]).unwrap();
    let hollow = combined(&outer,&cavity,Op::Cut,0.).unwrap();
    assert!(hollow.shells().is_empty());
    let (shells,lumps) = classify_shells(&hollow).unwrap();
    let mut ed = hollow.edit();
    ed.set_shells(shells,lumps).unwrap();
    let hollow = ed.finish();
    assert_eq!(hollow.shells().len(),2);
    assert_eq!(hollow.lumps().len(),1);
    assert_eq!(hollow.lumps()[0].voids.len(),1);
    assert!(hollow[hollow.lumps()[0].outer].outward);
    assert!(!hollow[hollow.lumps()[0].voids[0]].outward);

    // disjoint union: 2 outward shells, 2 lumps
    let other = block([40.,0.,0.],[50.,10.,10.]).unwrap();
    let two = combined(&outer,&other,Op::Union,0.).unwrap();
    let (shells,lumps) = classify_shells(&two).unwrap();
    assert_eq!(shells.len(),2);
    assert_eq!(lumps.len(),2);
    assert!(shells.iter().all(|s| s.outward));

    // shells that do not partition the faces are refused, not recorded (no panic)
    let mut ed = outer.clone().edit();
    assert!(ed.set_shells(vec![cad_kernel::topo::Shell {faces:vec![FaceId(0)],outward:true}],Vec::new()).is_err());
    assert_eq!(ed.as_brep().shells().len(),1);

    // rigid motions, reflection, and compaction preserve certified shells and lumps
    let moved = hollow.moved(&Rigid {t:[10.,0.,0.],..Rigid::identity()});
    assert_eq!(moved.shells().len(),2);
    assert_eq!(moved.lumps().len(),1);
    let compact = moved.compacted();
    assert_eq!(compact.shells().len(),2);
    assert_eq!(compact.lumps().len(),1);

    // structural edits invalidate certified shells/lumps
    let mut ed = outer.edit();
    let f = ed.pop_face().unwrap();
    assert!(ed.as_brep().shells().is_empty());
    assert!(ed.as_brep().lumps().is_empty());
    assert!(ed.certify_single_shell().is_err(),"an open boundary is never certified");
    ed.face(f);
    assert!(ed.as_brep().shells().is_empty());
    ed.certify_single_shell().unwrap();
    assert_eq!(ed.as_brep().shells().len(),1);
    assert_eq!(ed.as_brep().lumps().len(),1);
}

#[test]
fn cached_adjacency_matches_uses_and_invalidates_on_edit_and_clone() {
    let b = block([0.,0.,0.],[10.,8.,6.]).unwrap();
    let first_ptr = b.uses().as_ptr();
    let second_ptr = b.uses().as_ptr();
    assert!(std::ptr::eq(first_ptr,second_ptr),"Brep::uses() should cache its table");

    for e in b.edge_ids() {
        let u = b.edge_uses(e);
        assert_eq!(u.len(),2);
        for use_ in u {
            assert_eq!(b[use_.face].loops[use_.lp][use_.at].edge,e);
        }
    }

    // clone starts with an independent cache
    let c = b.clone();
    assert!(!std::ptr::eq(b.uses().as_ptr(),c.uses().as_ptr()));
    assert_eq!(b.uses(),c.uses());

    // structural edit invalidates cache and reflects the updated topology immediately
    let mut ed = c.edit();
    let removed = ed.pop_face().unwrap();
    for co in removed.loops.iter().flatten() {
        assert_eq!(ed.edge_uses(co.edge).len(),1);
    }
    ed.face(removed);
    let rebuilt = ed.finish();
    for e in rebuilt.edge_ids() {
        assert_eq!(rebuilt.edge_uses(e).len(),2);
    }
}

#[test]
fn typed_ids_index_brep_and_editor_and_keep_tables_separate() {
    let b = prism(&square([0.,0.,0.],[0.,0.,1.],5.),0.,10.).unwrap();
    let vids: Vec<VertexId> = b.vertex_ids().collect();
    let eids: Vec<EdgeId> = b.edge_ids().collect();
    let fids: Vec<FaceId> = b.face_ids().collect();
    let sids: Vec<ShellId> = b.shell_ids().collect();

    assert_eq!(vids.len(),b.vertices().len());
    assert_eq!(eids.len(),b.edges().len());
    assert_eq!(fids.len(),b.faces().len());
    assert_eq!(sids.len(),b.shells().len());

    for &v in &vids { assert_eq!(b[v].point(),b.vertex(v).point()); }
    for &e in &eids {
        let edge = &b[e];
        assert!(edge.v[0].index() < vids.len());
        assert!(edge.v[1].index() < vids.len());
    }
    for &f in &fids {
        assert_eq!(b[f].name,b.face(f).name);
        for c in b[f].loops.iter().flatten() {
            assert!(c.edge.index() < eids.len());
        }
    }
    for &s in &sids {
        for &f in &b[s].faces { assert!(f.index() < fids.len()); }
    }

    // Editor supports the same typed indexing
    let ed = b.edit();
    for &v in &vids { assert_eq!(ed[v].point(),ed.as_brep()[v].point()); }
    for &e in &eids { assert_eq!(ed[e].v,ed.as_brep()[e].v); }
    for &f in &fids { assert_eq!(ed[f].name,ed.as_brep()[f].name); }
}

#[test]
fn face_origin_separates_solid_and_face_without_control_chars() {
    let empty = FaceOrigin::empty();
    assert!(empty.is_empty());
    assert_eq!(empty.parts(),("",""));
    assert_eq!(empty.joined(),"");

    let prim = FaceOrigin::face("wall");
    assert_eq!(prim.parts(),("wall",""));
    assert_eq!(prim.own(),"wall");
    assert_eq!(prim.joined(),"wall");
    assert_eq!(prim,"wall");

    let mut placed = FaceOrigin::under("pocket","near");
    assert_eq!(placed.parts(),("pocket","near"));
    assert_eq!(placed.own(),"near");
    assert_eq!(placed.joined(),"pocket.near");
    // (a name under a solid equals no string: its dotted join is ambiguous, `placed.bore` and
    // `wall` against `placed` and `bore.wall`)
    assert_ne!(placed,"pocket.near");
    assert_ne!(FaceOrigin::under("a.b","c"),"a.b.c");
    assert_ne!(FaceOrigin::under("a","b.c"),"a.b.c");
    assert_eq!(FaceOrigin::from("pocket.near"),"pocket.near");
    assert_eq!(format!("{placed}"),"pocket.near");

    placed.place_under("placed.pocket");
    assert_eq!(placed.parts(),("placed.pocket","near"));
    assert_eq!(placed.joined(),"placed.pocket.near");

    // built primitive faces carry clean FaceOrigin with no '\u{1}' anywhere
    let b = prism(&square([0.,0.,0.],[0.,0.,1.],5.),0.,10.).unwrap();
    for f in b.faces() {
        assert!(!f.name.solid.contains('\u{1}'));
        assert!(!f.name.face.contains('\u{1}'));
        assert!(!f.name.joined().contains('\u{1}'));
    }
    assert!(b.faces().iter().any(|f| f.name == "near"));
    assert!(b.faces().iter().any(|f| f.name == "far"));
}

#[test]
fn face_source_history_is_carried_by_booleans_rounds_and_offsets() {
    // Boolean cut: every face carries From or Coincident referencing valid operand faces
    let a = block([0.,0.,0.],[20.,20.,10.]).unwrap();
    let pin = prism(&disc([10.,10.,-1.],[0.,0.,1.],4.),0.,12.).unwrap();
    let drilled = combined(&a,&pin,Op::Cut,0.).unwrap();
    assert_eq!(drilled.history().len(),drilled.faces().len());
    let mut saw_a = false;
    let mut saw_b = false;
    for f in drilled.face_ids() {
        match drilled.face_source(f).expect("Boolean records history") {
            FaceSource::From {operand: 0,face} => { assert!(face.index() < a.faces().len()); saw_a = true; }
            FaceSource::From {operand: 1,face} => { assert!(face.index() < pin.faces().len()); saw_b = true; }
            FaceSource::Coincident {a: (oa,fa),b: (ob,fb)} => {
                assert!(*oa <= 1 && *ob <= 1);
                assert!(fa.index() < a.faces().len().max(pin.faces().len()));
                assert!(fb.index() < a.faces().len().max(pin.faces().len()));
            }
            other => panic!("unexpected Boolean FaceSource: {other:?}"),
        }
    }
    assert!(saw_a && saw_b);

    // Coincident Boolean union records FaceSource::Coincident on the shared plane
    let left = block([0.,0.,0.],[10.,10.,10.]).unwrap();
    let right = block([5.,0.,0.],[15.,10.,10.]).unwrap();
    let united = combined(&left,&right,Op::Union,0.).unwrap();
    assert_eq!(united.history().len(),united.faces().len());
    assert!(united.history().iter().any(|s| matches!(s,FaceSource::Coincident {..})));

    // Rounds: kept faces carry From, round cylinders and corners carry Generated with parents
    let box_ = block([0.,0.,0.],[20.,20.,20.]).unwrap();
    let all_edges: Vec<usize> = (0..box_.edges().len()).collect();
    let rnd = rounded(&box_,&all_edges,2.,tolerance(box_.size())).unwrap();
    assert_eq!(rnd.history().len(),rnd.faces().len());
    assert_eq!(rnd.shells().len(),1);
    assert!(rnd.history().iter().any(|s| matches!(s,FaceSource::From {operand: 0,..})));
    assert!(rnd.history().iter().any(|s| matches!(s,FaceSource::Generated {parents} if parents.len() >= 2)));

    // Offsets: normal_sweep (carried) and grown/shrunk record history matching face count
    let cyl = prism(&disc([0.,0.,0.],[0.,0.,1.],5.),0.,10.).unwrap();
    let side = cyl.faces().iter().position(|f| matches!(f.surface,cad_kernel::geom::Surface::Cylinder(..))).unwrap();
    let sweep = normal_sweep(&cyl,side,[0.,1.]).unwrap();
    assert_eq!(sweep.history().len(),sweep.faces().len());
    assert!(sweep.history().iter().any(|s| matches!(s,FaceSource::Offset {face,..} if face.index() == side)));

    let g = grown(&box_,1.,Join::Round).unwrap();
    assert_eq!(g.history().len(),g.faces().len());
    let s = shrunk(&box_,1.,Join::Round).unwrap();
    assert_eq!(s.history().len(),s.faces().len());

    // Brep::sub slices history in lockstep with faces
    let last = FaceId::new(rnd.faces().len()-1);
    let sub = rnd.sub(&[FaceId(0),last]);
    assert_eq!(sub.history().len(),2);
    assert_eq!(sub.face_source(FaceId(0)),rnd.face_source(FaceId(0)));
    assert_eq!(sub.face_source(FaceId(1)),rnd.face_source(last));
    let _ = Frame::WORLD;
    let _ = Brep::default();
}
