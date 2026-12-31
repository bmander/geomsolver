//! The export's refusal vocabulary (`solid::export`) and the contracts a kernel's output answers
//! to (`solid::contracts`): the stage keys a harness records, and the mesh and cell judgements.
use gcs_core::solid::{admission,contracts::{self,CellVolume},export::{AtStage,ExportRefusal,Stage}};

#[test]
fn every_stage_key_reads_back_and_the_order_is_the_native_export() {
    for s in Stage::ORDER.into_iter().chain([Stage::Refine]) { assert_eq!(Stage::from_key(s.key()),Some(s)); }
    assert!(Stage::ORDER.windows(2).all(|w| w[0] < w[1]));
    assert!(!Stage::ORDER.contains(&Stage::Refine));
    assert_eq!(Stage::Admission.owner(),Some("class"));
    assert_eq!(Stage::Agreement.owner(),Some("gate"));
    assert_eq!(Stage::Written.owner(),None);
    assert_eq!(Stage::from_key("nothing"),None);
}

#[test]
fn a_refusal_says_its_message_and_keeps_its_stage() {
    let r: Result<(),ExportRefusal> = Err::<(),_>("the split removed 1 cells for 2 placements").at(Stage::Classify);
    let r = r.unwrap_err();
    assert_eq!((r.stage,r.to_string().as_str()),(Stage::Classify,"the split removed 1 cells for 2 placements"));
    let refused = admission::Error::Refused(admission::Refusal {condition:admission::Condition::Clearance,
        sweep:"removal".into(),message:"the tool lies in the blank".into(),witness:Some([1.,2.,3.]),asked:gcs_core::solid::admission::Asked::Generating});
    let text = refused.to_string();
    let r = ExportRefusal::from(refused);
    assert_eq!((r.stage,r.condition,r.witness),(Stage::Admission,Some(admission::Condition::Clearance),Some([1.,2.,3.])));
    assert_eq!(r.message,text);
}

#[test]
fn the_mesh_contract_refuses_a_cluster_of_microscopic_triangles() {
    // A fan of slivers about the origin, each well under a square micrometre at 1 mm a unit.
    let mut vertices = vec![[0.;3]];
    let mut triangles = Vec::new();
    for k in 0..=150 { vertices.push([1e-4*(k as f64).cos(),1e-4*(k as f64).sin(),0.]); }
    for k in 1..151u32 { triangles.push([0,k,k+1]); }
    let few = contracts::tiny_triangles(&vertices,&triangles[..contracts::MOST_TINY],1.);
    assert_eq!(few.count,contracts::MOST_TINY);
    assert!(few.clustered().is_ok());
    let many = contracts::tiny_triangles(&vertices,&triangles,1.);
    assert_eq!((many.count,many.total),(150,150));
    assert!(many.clustered().unwrap_err().contains("crumpled or folded"));
    // At a thousand millimetres a unit the same triangles are large.
    assert_eq!(contracts::tiny_triangles(&vertices,&triangles,1e3).count,0);
}

/// The contract is about clusters: slivers strung along a mesh's edges, a few in each millimetre,
/// pass however many there are in all; the same count in one millimetre is a crumpled patch.
#[test]
fn the_mesh_contract_refuses_a_cluster_not_a_count() {
    let sliver = |x: f64| [[x,0.,0.],[x+1e-3,0.,0.],[x,1e-5,0.]];
    let strung: Vec<[[f64;3];3]> = (0..3*contracts::MOST_TINY).map(|k| sliver(0.1+k as f64)).collect();
    let bunched: Vec<[[f64;3];3]> = (0..3*contracts::MOST_TINY).map(|k| sliver(0.1+k as f64*1e-3)).collect();
    let mesh = |t: &[[[f64;3];3]]| -> (Vec<[f64;3]>,Vec<[u32;3]>) {
        (t.iter().flatten().copied().collect(),(0..t.len() as u32).map(|k| [3*k,3*k+1,3*k+2]).collect())
    };
    let (v,t) = mesh(&strung);
    let spread = contracts::tiny_triangles_under(&v,&t,1.,1e-7);
    assert_eq!((spread.count,spread.densest),(3*contracts::MOST_TINY,1));
    assert!(spread.clustered().is_ok());
    let (v,t) = mesh(&bunched);
    let cluster = contracts::tiny_triangles_under(&v,&t,1.,1e-7);
    assert_eq!(cluster.densest,3*contracts::MOST_TINY);
    assert!(cluster.clustered().unwrap_err().contains("crumpled or folded"));
    // Over the area limit, nothing counts.
    assert_eq!(contracts::tiny_triangles_under(&v,&t,1.,1e-9).count,0);
}

#[test]
fn the_cell_contract_wants_one_congruent_removed_cell_per_placement() {
    let cell = |volume: f64| CellVolume {volume,point:[0.;3],wedge:None,shared:false};
    assert!(contracts::cells(&[cell(10.)],&[cell(1.),cell(1.)],&[2],0.005).is_ok());
    assert!(contracts::cells(&[cell(10.)],&[cell(1.)],&[2],0.005).unwrap_err().contains("removed 1 cells for 2"));
    assert!(contracts::cells(&[cell(10.)],&[cell(1.),cell(1.1)],&[2],0.005).unwrap_err().contains("not congruent"));
    assert!(contracts::cells(&[cell(1e-4)],&[cell(1.)],&[1],0.005).unwrap_err().contains("floor"));
    // Two sweeps at the same two indices (a crown and its relief): classes of one cell an index.
    // the floor holds whatever the bar
    assert!(contracts::cells(&[cell(10.)],&[cell(1e-4)],&[1],0.).unwrap_err().contains("floor"));
    let removed = [cell(1.),cell(0.2),cell(1.),cell(0.2),cell(0.5),cell(0.5)];
    assert!(contracts::cells(&[cell(10.)],&removed,&[2,2],0.005).is_ok());
    assert!(contracts::cells(&[cell(10.)],&removed[..5],&[2,2],0.005).unwrap_err().contains("1 of 0.5"));
    assert!(contracts::cells(&[cell(10.)],&removed,&[2,3],0.005).unwrap_err().contains("one count"));
}

/// **What several placements of one sweep remove is a cell of its own, and no placement's second**
/// (#1864): eleven tooth spaces crossing above teeth cut to a point part the blank into what each
/// cuts alone and what each two neighbours both do. A placement's own cut in two pieces is refused all
/// the same, whatever is shared beside it, and where its lesser piece is.
#[test]
fn the_cell_contract_reads_a_crossing_of_one_sweeps_placements_as_theirs() {
    let cell = |volume: f64,shared: bool| CellVolume {volume,point:[1.,2.,3.],wedge:None,shared};
    let cut = |own: &[f64],shared: &[f64]| {
        let removed: Vec<CellVolume> = own.iter().map(|&v| cell(v,false)).chain(shared.iter().map(|&v| cell(v,true))).collect();
        contracts::cells(&[cell(10.,false)],&removed,&[11],0.005)
    };
    let (whole,crossing) = ([3574.9;11],[0.0092;11]);
    cut(&whole,&crossing).unwrap();
    // (as many cells the size of a crossing, each a placement's own)
    let parted: Vec<f64> = [whole,crossing].concat();
    assert!(cut(&parted,&[]).unwrap_err().contains("removed 22 cells for 11 placements: the least of 0.009200 mm³ near [1.0, 2.0, 3.0]"));
    let why = cut(&parted,&crossing).unwrap_err();
    assert!(why.contains("removed 33 cells for 11 placements, 11 of them cut by more than one: the least of"),"{why}");
    assert!(cut(&whole[1..],&crossing).unwrap_err().contains("removed 21 cells for 11 placements"));
    assert!(cut(&whole,&crossing[1..]).unwrap_err().contains("10 of 0.009200 mm³"));
    let mut unlike = whole;
    unlike[4] = 3574.;
    assert!(cut(&unlike,&crossing).unwrap_err().contains("not congruent"));
}

/// **A small removed cell passes only where it is shown to be the drawing's own** (#904 A1): two
/// different sweeps bound it and it is thicker than twice the fit's bar. As thin as two fits of one
/// surface may stand apart it is a sliver of near-tangent sheets, and a kept one is refused whatever
/// is known of it.
#[test]
fn a_small_cell_passes_only_as_a_wedge_two_sweeps_leave() {
    let cell = |volume: f64,wedge: Option<f64>| CellVolume {volume,point:[0.;3],wedge,shared:false};
    let (kept,cut) = (cell(10.,None),cell(1.,None));
    let read = |small: CellVolume,bar: f64| contracts::cells(&[kept],&[cut,small],&[1,1],bar);
    assert!(read(cell(5.6e-4,Some(0.0132)),0.005).is_ok());
    for (small,bar) in [(cell(5.6e-4,Some(0.0132)),0.01),(cell(5.6e-4,Some(0.01)),0.005),(cell(5.6e-4,Some(1e-4)),0.005),
        (cell(5.6e-4,None),0.005),(cell(5.6e-4,Some(0.0132)),f64::INFINITY)] {
        assert!(read(small,bar).unwrap_err().contains("floor"),"{small:?} at a bar of {bar}");
    }
    assert!(contracts::cells(&[kept,cell(5.6e-4,Some(1.))],&[cut],&[1],0.005).unwrap_err().contains("floor"));
    // the pinion's own, square of corner: 5 mm long, legs of 13.4 µm and 17 µm, its two cut faces
    // placements of two sweeps, or of one, or one of them the blank's
    use gcs_core::brep::{build::{prism,Profile,ProfileEdge},props,sweep::sector::wedge};
    let (a,b): (f64,f64) = (0.0134,0.017);
    let at = [[0.,0.,0.],[a,0.,0.],[0.,b,0.]];
    let sides = (0..3).map(|i| ProfileEdge::Line {a:at[i],b:at[(i+1)%3]}).collect();
    let mut cut = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![sides],names:Vec::new()},0.,5.).unwrap();
    let mut k = 0;
    cut.rename_faces(|_,name| { name.solid = ["flank 3","relief 3"].get(k).unwrap_or(&"blank").to_string(); k += 1; });
    let read = |sweeps: [Option<usize>;2]| wedge(&cut,|key| match key { "flank 3" => sweeps[0],"relief 3" => sweeps[1],_ => None }).unwrap();
    assert!(props::volume(&cut) < contracts::LEAST_CELL);
    let (thick,ball) = (read([Some(4),Some(7)]).unwrap(),a+b-a.hypot(b));
    assert!(thick <= ball && thick > ball-2e-4,"{thick} against {ball}");
    assert_eq!((read([Some(4),Some(4)]),read([Some(4),None])),(None,None));
}

/// **A piece left out whole is not written** (#699): a V groove's block with a pin standing on it that
/// no cut reaches. Built, the pin is taken off the solid with every face it had, as a second patch of
/// contacts nobody saw once took such pieces: what is left is a sound solid whose every face but the
/// pin's own seat lies where the drawing has one, so the probes off its faces agree, and only those
/// in the blank see the pin gone. So it is for a body built from that one, whose blank is its
/// operand's.
#[test]
fn a_piece_left_out_whole_is_refused_by_the_blank_it_was_cut_from() {
    use gcs_core::brep::{boolean::{combined,Op},build::{disc,prism},export};
    let e = fixtures::read(&format!("{}{}",crate::solid_sweeps_examples::text("vgroove.sv").replace("(cut)","(cut, union)"),"
in std.top {
  private o := point
  private rim := circle(o) hint(r: 0.15)
  radius(0.15mm) rim
  o coords(du: 10mm, dv: 3.5mm) std.top
}
pin := solid(std.solids.Prism(face(rim), from: 9mm, to: 11mm))
pin union block
whole := solid(block)
construction peg := solid(std.solids.Prism(face(rim), from: -1mm, to: 1mm))
peg union whole
"));
    let around = prism(&disc([10.,3.5,10.],[0.,0.,1.],1.),0.,3.).unwrap();
    for (name,tolerance) in [("block",None),("block",Some(gcs_core::solid::export::Tolerance::FABRICATION)),("whole",None)] {
        let body = fixtures::solid(&e,name);
        let (exact,_) = crate::common::saying(|say| export::exact(&e.sketch,body,None,tolerance,say));
        let exact = exact.unwrap();
        let (stl,said) = crate::common::saying(|say| export::stl(&e.sketch,body,&exact,tolerance,say));
        stl.unwrap_or_else(|r| panic!("{name} {tolerance:?}: {r}"));
        assert!(said.contains("0 in material the solid has not, 0 undecided"),"{said}");
        let short = export::Exact {solid:combined(&exact.solid,&around,Op::Cut,0.).unwrap(),..exact};
        short.solid.check(1e-6).unwrap();
        let (stl,said) = crate::common::saying(|say| export::stl(&e.sketch,body,&short,tolerance,say));
        let r = stl.expect_err("the pin is missing");
        assert!(r.stage == Stage::Agreement && r.message.contains("is missing material the drawing leaves"),"{r}");
        // (the check of the faces it has passed)
        assert!(said.contains(" 0 disagree"),"{said}");
        let at = r.witness.unwrap();
        assert!((at[0]-10.).hypot(at[1]-3.5) < 0.15 && at[2] > 10. && at[2] < 11.,"{at:?}");
    }
}

/// **The lattice a blank is searched on is of about two thousand points whatever its shape**: its
/// layers no farther apart than the spacing it says, a thin side given one.
#[test]
fn a_blanks_lattice_is_as_many_points_thin_or_not() {
    for side in [[10.,10.,10.],[1000.,1000.,0.001],[0.01,3000.,0.01],[300.,20.,5.]] {
        let (points,step) = gcs_core::solid::agreement::lattice(([-1.,2.,3.],std::array::from_fn(|k| [-1.,2.,3.][k]+side[k])));
        assert!((1500..=8000).contains(&points.len()),"{side:?}: {} points",points.len());
        for k in 0..3 {
            let mut at: Vec<f64> = points.iter().map(|p| p[k]-[-1.,2.,3.][k]).collect();
            at.sort_by(f64::total_cmp);
            assert!(at[0] > 0. && at[at.len()-1] < side[k],"{side:?}: a point outside the box");
            assert!(at.windows(2).all(|w| w[1]-w[0] <= step*(1.+1e-9)),"{side:?}: layers over {step} apart");
        }
    }
}

/// **A mesh says which points it holds as its solid does**: a ring with a rod through its hole, and
/// a ball's cavity in a block, at points drawn at random, and at the corners' own lines of sight.
#[test]
fn a_mesh_holds_the_points_its_solid_does() {
    use gcs_core::brep::{boolean::{combined, Op}, build::{block, disc, prism, sphere, torus}, mesh::mesh, query::{Located, Place}};
    let ring = torus([0., 0., 0.], [0., 0., 1.], 5., 1.5).unwrap();
    let rod = prism(&disc([0., 0., -4.], [0., 0., 1.], 2.), 0., 8.).unwrap();
    let hollow = combined(&block([-3.; 3], [3.; 3]).unwrap(), &sphere([0.; 3], [0., 0., 1.], 2.).unwrap(), Op::Cut, 0.).unwrap();
    for b in [combined(&ring, &rod, Op::Union, 0.).unwrap(), hollow] {
        let m = mesh(&b, 1e-3, 0.35).unwrap();
        let (solid, within) = (Located::new(&b, 1e-7), gcs_core::solid::agreement::Within::of(&m.pts, &m.tris));
        let (lo, hi) = b.bounds();
        let mut rng = gcs_core::rng::Rng::new(699);
        let mut clear = 0;
        for i in 0..20_000 {
            // (and toward a corner, whose edges a ray from here may meet)
            let p: [f64; 3] = if i % 4 == 0 { m.pts[i % m.pts.len()].map(|x| x - (i % 7) as f64 * 0.31) }
                else { std::array::from_fn(|k| rng.uniform(lo[k] - 0.5, hi[k] + 0.5)) };
            if solid.signed_near(p, 0.01).is_some() { continue }
            clear += 1;
            let place = solid.solid_place(p);
            if place == Place::On { continue }
            assert_eq!(within.holds(p), Some(place == Place::In), "{p:?}");
        }
        assert!(clear > 15_000, "{clear}");
    }
}
