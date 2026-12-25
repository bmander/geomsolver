//! **The arrangement of any number of solids at once** (#735 A4, `brep::boolean::arrangement`):
//! every face of every operand split by all the others in one pass, the cells of the complex they
//! part space into classified by whether each lies in each operand (`members`), and a Boolean the
//! boundary between the cells it keeps and the rest (`selected`). Held to what is known apart from
//! it: the same solid as the pairwise Booleans run one after another (`combined`), by volume and
//! by validity; every cell's membership against the operands read directly; and the arrangement
//! unchanged, cell for cell, whatever the operands' order (the determinism gate).
use crate::brep::block;
use crate::complex::volumes;
use cad_kernel::boolean::{arrangement,combined,members,selected,Op};
use cad_kernel::build::{disc,prism,sphere};
use cad_kernel::props::volume;
use cad_kernel::query::{Located,Place};
use cad_kernel::topo::Brep;

fn close(a: f64,b: f64,rel: f64) { assert!((a-b).abs() <= rel*b.abs().max(1.),"{a} against {b}"); }

/// Three blocks, each crossing the other two, where three faces of three operands meet at points
/// no edge of any passes; and a ball and a rod crossing them.
fn operands() -> Vec<Brep> {
    vec![block([0.;3],[2.,2.,2.]),block([1.,1.,1.],[3.,3.,3.]),block([0.5,1.5,-1.],[1.5,2.5,1.5]),
        sphere([1.7,0.4,1.2],[0.,0.,1.],0.8).unwrap(),prism(&disc([0.3,0.3,-0.5],[0.,0.,1.],0.4),0.,4.).unwrap()]
}

/// **Three blocks arranged at once are the pairwise Booleans run in turn**: each Boolean a
/// selection of the one arrangement's cells — the union, the first less the others, what all three
/// share, and what lies in exactly one — the same volume as `combined` gives, and a valid boundary.
#[test]
fn three_blocks_arranged_at_once_are_their_booleans_in_turn() {
    let ops = operands();
    let (a,b,c) = (&ops[0],&ops[1],&ops[2]);
    let all = [a,b,c];
    let complex = arrangement(&all,1e-9).unwrap();
    complex.check(1e-9).unwrap();
    let pair = |x: &Brep,y: &Brep,op| combined(x,y,op,0.).unwrap();
    let cases: Vec<(&dyn Fn(&[bool]) -> bool,f64)> = vec![
        (&|m| m.iter().any(|&x| x),volume(&pair(&pair(a,b,Op::Union),c,Op::Union))),
        (&|m| m[0] && !m[1] && !m[2],volume(&pair(&pair(a,b,Op::Cut),c,Op::Cut))),
        (&|m| m.iter().all(|&x| x),volume(&pair(&pair(a,b,Op::Common),c,Op::Common))),
    ];
    for (keep,expected) in cases {
        let s = selected(&all,keep,1e-9).unwrap();
        s.brep.check(1e-9).unwrap();
        close(volume(&s.brep),expected,1e-9);
    }
    // what lies in exactly one: the cells' volumes, read three ways
    let inside = members(&complex,&all,1e-9).unwrap();
    let cells = complex.cells().unwrap();
    let one: f64 = (1..cells.len()).filter(|&k| inside[k].iter().filter(|&&x| x).count() == 1).map(|k| cells[k].volume).sum();
    let s = selected(&all,&|m| m.iter().filter(|&&x| x).count() == 1,1e-9).unwrap();
    s.brep.check(1e-9).unwrap();
    close(volume(&s.brep),one,1e-9);
}

/// **Every cell's membership is what its points read against each operand**: at a point deep
/// inside each cell, each operand's own classification of the point agrees with `members`.
#[test]
fn every_cells_membership_is_its_points_against_each_operand() {
    let ops = operands();
    let all: Vec<&Brep> = ops.iter().collect();
    let complex = arrangement(&all,1e-9).unwrap();
    complex.check(1e-9).unwrap();
    let inside = members(&complex,&all,1e-9).unwrap();
    let located: Vec<Located> = all.iter().map(|b| Located::new(b,1e-9)).collect();
    for c in 1..complex.cells().unwrap().len() {
        let p = complex.inside(c).unwrap().unwrap();
        for (k,l) in located.iter().enumerate() {
            assert_eq!(l.solid_place(p) == Place::In,inside[c][k],"cell {c} at {p:?} against operand {k}");
        }
    }
    // the union of all five is the pairwise union
    let union = all[1..].iter().fold(all[0].clone(),|u,b| combined(&u,b,Op::Union,0.).unwrap());
    let s = selected(&all,&|m| m.iter().any(|&x| x),1e-9).unwrap();
    s.brep.check(1e-9).unwrap();
    close(volume(&s.brep),volume(&union),1e-8);
}

/// **The arrangement is the same whatever the operands' order** (#735's determinism gate): the
/// cells' volumes, and every selection's, the same for the operands in any of several orders.
#[test]
fn the_arrangement_is_the_same_in_any_order_of_its_operands() {
    let ops = operands();
    let base: Vec<&Brep> = ops.iter().collect();
    let first = volumes(&arrangement(&base,1e-9).unwrap());
    for order in [[4,3,2,1,0],[2,0,4,1,3],[1,4,0,3,2]] {
        let ordered: Vec<&Brep> = order.iter().map(|&k| &ops[k]).collect();
        let v = volumes(&arrangement(&ordered,1e-9).unwrap());
        assert_eq!(v.len(),first.len(),"{order:?}: {} cells against {}",v.len(),first.len());
        for (x,y) in v.iter().zip(&first) { close(*x,*y,1e-9); }
    }
}

/// **Coincident faces are one face of the complex, naming each operand**: two blocks stacked share
/// the plane between them over a square, one face with both blocks among its origins, facing
/// opposite ways; their union is one block, its middle gone.
#[test]
fn coincident_faces_are_one_face_naming_both() {
    let (a,b) = (block([0.;3],[1.,1.,1.]),block([0.,0.,1.],[1.,1.,2.]));
    let c = arrangement(&[&a,&b],1e-9).unwrap();
    c.check(1e-9).unwrap();
    let shared: Vec<_> = c.origins.iter().filter(|o| o.len() > 1).collect();
    assert_eq!(shared.len(),1);
    assert!(shared[0].iter().any(|o| o.operand == 1 && !o.alike));
    let u = selected(&[&a,&b],&|m| m[0] || m[1],1e-9).unwrap();
    u.brep.check(1e-9).unwrap();
    close(volume(&u.brep),2.,1e-12);
    assert_eq!(u.brep.faces().len(),10,"each side face whole on each block, the middle gone");
}

/// A block split by a wavy B-spline sheet (traced meetings, the sheet's foot found by search at
/// every step) and a ball beside it: the split's cells, as bits — each cell's volume, faces and
/// vertices — folded into one number.
fn split_fingerprint() -> u64 {
    use cad_kernel::nurbs::{interpolate_net,Parametrization};
    let (rows,cols) = (9,9);
    let pts: Vec<[f64;3]> = (0..rows).flat_map(|i| (0..cols).map(move |j| {
        let (x,y) = (-5.+10.*i as f64/(rows-1) as f64,-5.+10.*j as f64/(cols-1) as f64);
        [x,y,0.6*(0.7*x).sin()*(0.5*y+0.3).cos()+0.2]
    })).collect();
    let net = interpolate_net(&pts,rows,cols,Parametrization::ChordLength).unwrap();
    let [[a,z],[c,d]] = net.domain();
    let sheet = cad_kernel::build::grid_sheet(&net,&[a,z],&[c,(c+d)/2.,d],&["wave".into()],[false,false]).unwrap();
    let block = block([-3.,-3.,-2.],[3.,3.,2.]);
    let cells = cad_kernel::boolean::split(&block,&sheet,1e-6).unwrap();
    fingerprint(&cells)
}

/// Solids as bits — each one's volume, faces and vertices — folded into one number.
fn fingerprint(cells: &[Brep]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    let mut fold = |x: u64| { h ^= x; h = h.wrapping_mul(0x100000001b3); };
    for cell in cells {
        fold(volume(cell).to_bits());
        fold(cell.faces().len() as u64);
        for v in cell.vertices() { for k in 0..3 { fold(v.p[k].to_bits()); } }
    }
    h
}

/// **A split is the same narrated or not, run again and on another thread** (#735's determinism
/// gate): the same bits. A search's warm start is forgotten at every arrangement and every parallel
/// item, and narration keeps it as it was (`util::warm`), so what a thread asked before — or what
/// the narration asked — reaches no result. The narrated run is this one under a context that says
/// its Booleans (`Context`, #1082: what `SOLVENT_BREP_DEBUG` asks of a caller that reads it).
#[test]
fn a_split_is_the_same_narrated_or_not_on_any_thread() {
    let here = split_fingerprint();
    assert_eq!(split_fingerprint(),here,"run again");
    assert_eq!(std::thread::spawn(split_fingerprint).join().unwrap(),here,"on another thread");
    let narrated = cad_kernel::Context::new().saying(cad_kernel::Say::Booleans).run(split_fingerprint);
    assert_eq!(narrated,here,"narrated");
}

/// The union of `operands`, in their order, as bits folded into one number (`split_fingerprint`'s
/// fold).
fn union_fingerprint() -> u64 {
    let all = operands();
    let union = all[1..].iter().fold(all[0].clone(),|u,b| combined(&u,b,Op::Union,0.).unwrap());
    fingerprint(&[union])
}

/// **Two Booleans share nothing** (#1082): run on two threads at once, or one after another in
/// either order, each gives the same bits — no cache, memo or count of one reaches the other.
#[test]
fn two_booleans_share_nothing_on_two_threads_or_in_either_order() {
    let (split,union) = (split_fingerprint(),union_fingerprint());
    assert_eq!((union_fingerprint(),split_fingerprint()),(union,split),"the other order");
    let (a,b) = std::thread::scope(|s| {
        let a = s.spawn(split_fingerprint);
        let b = s.spawn(union_fingerprint);
        (a.join().unwrap(),b.join().unwrap())
    });
    assert_eq!((a,b),(split,union),"on two threads at once");
}

/// A solid of revolution about z whose meridian is the rational quadratic through `poles` (middle
/// weight `w`), closed down the axis at both ends: the hyperboloids a leaning edge turns into
/// (`swept::closed`), as built there.
fn turned_conic(poles: [[f64;3];3],w: f64) -> Brep {
    use cad_kernel::build::{revolve,Profile,ProfileEdge};
    let s = cad_kernel::nurbs::BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],poles.to_vec(),vec![1.,w,1.]).unwrap();
    let (a,b) = (poles[0],poles[2]);
    let profile = Profile {origin:[0.;3],normal:[0.,1.,0.],names:vec![],loops:vec![vec![
        ProfileEdge::Line {a:[0.,0.,a[2]],b:a},ProfileEdge::Spline(std::sync::Arc::new(s)),
        ProfileEdge::Line {a:b,b:[0.,0.,b[2]]},ProfileEdge::Line {a:[0.,0.,b[2]],b:[0.,0.,a[2]]}]]};
    revolve(&profile,[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// A block standing on the plane through `o` with unit normal `n`, far wider than `domain`.
fn half_space(o: [f64;3],n: [f64;3]) -> Brep { prism(&cad_kernel::build::square(o,n,20.),0.,20.).unwrap() }

/// The box the leaning block's part turn is arranged in, and its waisted hyperboloid: the throat
/// of radius 3 at the height where the cylinder of that radius touches it round a circle.
fn waisted() -> (Brep,Brep) {
    (block([-6.,-6.,-5.],[6.,6.,5.]),turned_conic([[3.0867985099372675,0.,0.5330806309078084],
        [2.974760969788629,0.,0.7067599136694217],[3.0075175436766224,0.,0.8759784383632598]],1.012095400943987))
}

/// `operands` arranged within `domain` at `tol`, each operand's cells (`members`) its common with
/// the domain (`combined`), by volume: no cell joined across a face it should part.
fn arranged_exactly(domain: &Brep,operands: &[&Brep],tol: f64) {
    let complex = cad_kernel::boolean::arrangement_within(domain,operands,tol).unwrap();
    complex.check(tol).unwrap();
    let cells = complex.cells().unwrap();
    let all: Vec<&Brep> = std::iter::once(domain).chain(operands.iter().copied()).collect();
    let inside = members(&complex,&all,tol).unwrap();
    for k in 1..all.len() {
        let mine: f64 = (1..cells.len()).filter(|&c| inside[c][k]).map(|c| cells[c].volume).sum();
        close(mine,volume(&combined(domain,all[k],Op::Common,tol).unwrap()),1e-6);
    }
}

/// **A plane crossing where two surfaces touch crosses there once** (#735 A3): a cylinder of radius
/// 3 and the hyperboloid whose throat it touches round a circle, cut by a leaning plane through
/// the circle. On the plane the two meetings it lays (an ellipse, a conic) are tangent where it
/// crosses the circle, so their crossing is placed where the hyperboloid crosses the cylinder's
/// meeting with the plane's — or, where the three touch, at the vertex already there — not a
/// hair along the stretch the two tangent curves stay within reach of each other. Through the
/// seams (the plane through them) and off them.
#[test]
fn a_plane_crossing_where_two_surfaces_touch_crosses_there_once() {
    let (domain,waist) = waisted();
    let cylinder = prism(&disc([0.,0.,-0.8759784383632598],[0.,0.,1.],3.),0.,2.*0.8759784383632598).unwrap();
    let through = half_space([0.,-0.2571733555915885,0.704529534635534],[0.,-0.34289780745545134,0.9393727128473789]);
    let off = half_space([-0.4270845953111909,-0.19545849139507201,0.1714489037277257],[-0.8541691906223818,-0.39091698279014403,0.3428978074554514]);
    for tol in [1e-6,1e-7] {
        arranged_exactly(&domain,&[&cylinder,&through,&waist],tol);
        arranged_exactly(&domain,&[&off,&cylinder,&waist],tol);
    }
}

/// **A plane tangent to a hyperboloid at its throat crosses it in two rulings, cut where they
/// cross** (a singular point of a meeting, #735 A2): their crossing, the point the plane touches,
/// a vertex of both. At a tenth of the tolerance the hyperboloid's own rounding shows: the meeting
/// is a hyperbola's two branches passing close by the throat, and the faces round each branch are
/// read where they stand apart, not at its middle beside the throat, where all are nearly tangent.
#[test]
fn a_plane_tangent_to_a_hyperboloid_at_its_throat_is_cut_along_its_rulings() {
    let (domain,waist) = waisted();
    let o = [-1.2484405096414273,2.727892280477045,0.];
    for n in [[0.4161468365471424,-0.9092974268256817,0.],[-0.4161468365471424,0.9092974268256817,0.]] {
        arranged_exactly(&domain,&[&half_space(o,n),&waist],1e-6);
    }
    let wide = turned_conic([[4.065504278801209,0.,0.5330806309078084],[3.9809075908084663,0.,0.705801157314606],
        [4.005641243986119,0.,0.8759784383632598]],1.0068425080938888);
    let o = [-1.6645873461885696,3.637189707302727,0.];
    for n in [[-0.4161468365471424,0.9092974268256817,0.],[0.4161468365471424,-0.9092974268256817,0.]] {
        for tol in [1e-6,1e-7] { arranged_exactly(&domain,&[&half_space(o,n),&wide],tol); }
    }
}

/// **Two hyperboloids meeting at a shallow angle, crossed by a plane, are cut where all three meet**
/// (#735 A3): mirror images of each other, they meet round a circle at a few degrees, a meeting
/// traced only to the tolerance over that angle's sine — the reach a crossing with it is read to
/// (`on_meeting`), then placed on all three surfaces. At a tenth of the tolerance too.
#[test]
fn a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet() { crossing_a_shallow_meeting(1e-6) }

/// The same at a tenth of the tolerance, where the traced meeting stands farther than a vertex's
/// reach off the exact one.
#[test]
fn a_plane_crossing_a_shallow_meeting_is_cut_where_the_three_meet_at_a_tenth_of_the_tolerance() { crossing_a_shallow_meeting(1e-7) }

/// `a_plane_crossing_a_shallow_meeting_…` at `tol`.
fn crossing_a_shallow_meeting(tol: f64) {
    let domain = block([-6.,-6.,-5.],[6.,6.,5.]);
    let plane = half_space([0.,-0.2571733555915885,0.704529534635534],[0.,-0.34289780745545134,0.9393727128473789]);
    let lower = turned_conic([[4.005641243986119,0.,-0.8759784383632598],[4.019183976272764,0.,-0.1766743424143582],
        [4.065504278801209,0.,0.5330806309078084]],1.0020367458049737);
    let upper = turned_conic([[4.065504278801209,0.,-0.5330806309078084],[4.019183976272764,0.,0.17667434241435764],
        [4.005641243986119,0.,0.8759784383632598]],1.0020367458049662);
    arranged_exactly(&domain,&[&plane,&lower,&upper],tol);
}

/// **A Boolean lays a touch as an edge and takes it back out where a face is kept on both sides of
/// it** (#735, `boolean::combined`): a rod lying on a block's top touches it along a line, which
/// the Boolean's complex is split along as any arrangement is; the block's top and the rod's side
/// are each kept on both sides of it, so each is whole again in the result, the two faces touching
/// there as they do. United, cut either way, each is its volume and its faces, a valid boundary.
#[test]
fn a_boolean_lays_a_touch_and_heals_it_where_a_face_is_kept_on_both_sides() {
    use std::f64::consts::PI;
    let top = block([-2.,-2.,-1.],[2.,2.,0.]);
    let rod = prism(&disc([-1.,0.,1.],[1.,0.,0.],1.),0.,2.).unwrap();
    for (a,b,op,v,faces) in [(&top,&rod,Op::Union,16.+2.*PI,9),(&rod,&top,Op::Union,16.+2.*PI,9),
        (&top,&rod,Op::Cut,16.,6),(&rod,&top,Op::Cut,2.*PI,3)] {
        let out = combined(a,b,op,0.).unwrap();
        out.check(1e-9).unwrap();
        close(volume(&out),v,1e-9);
        assert_eq!(out.faces().len(),faces,"{op:?}");
    }
}

/// **A hole whose end caps touch the bore and the rim** (the V-twin's crank disc, its set screw's
/// hole along a radius from the bore to the rim): each flat cap is tangent to a cylinder of the
/// disc along a line, laid in the Boolean's complex as an edge and inside the bore's face a slit —
/// both its sides that face's — closed again in the result, at any angle round the disc. The
/// volume the hole takes is its section's run from the bore's tangent plane to the rim,
/// `∫∫ (√(R² − y²) − r) dy dz` over its disc, apart from the build.
#[test]
fn a_hole_whose_caps_touch_the_bore_and_the_rim_is_cut_whole() {
    use std::f64::consts::{FRAC_PI_2,PI};
    let (rim,bore,hole,depth) = (20.,4.,1.5,6.);
    let plate = prism(&disc([0.,0.,-depth/2.],[0.,0.,1.],rim),0.,depth).unwrap();
    let hub = prism(&disc([0.,0.,-depth/2.],[0.,0.,1.],bore),0.,depth).unwrap();
    let body = combined(&plate,&hub,Op::Cut,0.).unwrap();
    // y = hole sin θ across the hole's disc: its chord 2 hole cos θ
    let taken = crate::brep::simpson(-FRAC_PI_2,FRAC_PI_2,400,|th: f64| {
        let y = hole*th.sin();
        2.*hole*hole*th.cos()*th.cos()*((rim*rim-y*y).sqrt()-bore)
    });
    let expected = PI*(rim*rim-bore*bore)*depth-taken;
    for k in 0..12 {
        let a = 0.3+0.47*k as f64;
        let (c,s) = (a.cos(),a.sin());
        let bored = prism(&disc([bore*c,bore*s,0.],[c,s,0.],hole),0.,rim-bore).unwrap();
        let out = combined(&body,&bored,Op::Cut,0.).unwrap();
        out.check(1e-9).unwrap();
        close(volume(&out),expected,1e-9);
        assert_eq!(out.faces().len(),6,"at {a}: the plate's two, the rim, the bore, the hole and its cap");
    }
}

/// **A split lays a touch as a Boolean does, and heals it out of each cell** (`boolean::split`): a
/// block split by a plane across it and by a tube lying on its top, touching it along a line — the
/// line laid as an edge in the complex, and in each cell the block's top whole again. Two cells of
/// half the block each, six faces each, valid.
#[test]
fn a_split_heals_a_touch_out_of_each_cell() {
    use cad_kernel::build::{face,square,tube};
    let block = block([-2.,-2.,-1.],[2.,2.,0.]);
    // the tube along y on the top, touching it along x = 0.5; the plane x = 0 across the block
    let across = face(&square([0.,0.,-0.5],[1.,0.,0.],5.)).unwrap();
    let rod = tube([0.5,-3.,1.],[0.,1.,0.],1.,6.,2).unwrap();
    let cells = cad_kernel::boolean::split(&block,&across.joined(&rod),1e-9).unwrap();
    assert_eq!(cells.len(),2);
    for c in &cells {
        c.check(1e-9).unwrap();
        close(volume(c),8.,1e-9);
        assert_eq!(c.faces().len(),6,"the block's half, its top whole");
    }
}

/// **A sheet's piece that parts nothing is no cell** (#812, `boolean::split`): a block split by a
/// plane across it and by a square standing wholly inside its upper half, touching nothing — the
/// square's two sides a shell of their own, which was returned as a cell of volume nought with no
/// point inside it, and a 64-tooth gear built whole was refused for it. Two cells of half the block
/// each, six faces each. A square slit into the block from its top is of its cell: one cell of
/// eight faces, the slit's two sides among them.
#[test]
fn a_sheets_piece_parting_nothing_is_no_cell() {
    use cad_kernel::build::{face,square};
    let block = block([-2.,-2.,-2.],[2.,2.,2.]);
    let across = face(&square([0.,0.,0.],[0.,0.,1.],3.)).unwrap();
    let fin = face(&square([0.,0.,1.],[1.,0.,0.],0.5)).unwrap();
    let cells = cad_kernel::boolean::split(&block,&across.joined(&fin),1e-9).unwrap();
    assert_eq!(cells.len(),2,"{:?}",cells.iter().map(|c| (volume(c),c.faces().len())).collect::<Vec<_>>());
    for c in &cells {
        c.check(1e-9).unwrap();
        close(volume(c),32.,1e-12);
        assert_eq!(c.faces().len(),6,"the block's half, the fin no face of it");
    }
    let slit = face(&square([0.5,0.,2.],[1.,0.,0.],1.)).unwrap();
    let cells = cad_kernel::boolean::split(&block,&slit,1e-9).unwrap();
    assert_eq!(cells.len(),1);
    close(volume(&cells[0]),64.,1e-12);
    assert_eq!(cells[0].faces().len(),8,"the block's six, the slit's two sides");
}

/// **A bilinear sheet's block in common with a drum is the drum under the sheet** (#796): the block
/// under the saddle `z = 10 + xy/8` over the square |x|, |y| ≤ 10, floored at z = −5 (four bilinear
/// nets round it, lofted along x), and a drum of radius 8 about z standing on z = 0 share the drum
/// cut by the saddle — its floor, its wall and the saddle's piece over it: 640π by volume, and by
/// area the floor's 64π, the wall's 160π and the saddle's (128π/3)(2√2 − 1). A ray from inside the
/// block met its side at the middle of the stretch the side's box clipped it to, on the face the
/// search for the crossing halved its first box along, and neither half found it: the drum's floor
/// and the wall below the saddle read outside the block, and the selection refused a shell kept on
/// one side and dropped on the other (brep-bench's `geometry/saddle-drum`, refused by 0.4.0). Every
/// point of a grid through the block reads where it stands.
#[test]
fn a_bilinear_sheets_block_in_common_with_a_drum_is_the_drum_under_the_sheet() {
    use cad_kernel::build::lofted;
    use cad_kernel::nurbs::Net;
    use cad_kernel::props::area;
    use std::f64::consts::PI;
    const HALF: f64 = 10.;
    const BELOW: f64 = -5.;
    let saddle = |x: f64,y: f64| 10.+x*y/8.;
    let net = |a: [[f64;3];2],b: [[f64;3];2]| {
        let l = vec![0.,0.,1.,1.];
        Net::of(1,1,l.clone(),l,vec![a.to_vec(),b.to_vec()],None)
    };
    let floor = |y: f64| [[-HALF,y,BELOW],[HALF,y,BELOW]];
    let top = |y: f64| [[-HALF,y,saddle(-HALF,y)],[HALF,y,saddle(HALF,y)]];
    let nets = vec![net(floor(-HALF),floor(HALF)),net(floor(HALF),top(HALF)),net(top(HALF),top(-HALF)),net(top(-HALF),floor(-HALF))];
    let under = lofted([0.,0.,0.],[1.,0.,0.],[-HALF,HALF],vec![nets]).unwrap();
    // its inside read as it is, a step clear of its boundary
    let located = Located::new(&under,cad_kernel::geom::tolerance_over(under.size(),0.));
    let mut misread = Vec::new();
    for i in 0..13 { for j in 0..13 { for k in 0..13 {
        let p = [-9.+1.5*i as f64,-9.+1.5*j as f64,-6.+2.5*k as f64];
        let depth = (p[2]-BELOW).min(saddle(p[0],p[1])-p[2]);
        if depth.abs() < 0.1 { continue }
        let place = located.solid_place(p);
        if place != if depth > 0. { Place::In } else { Place::Out } { misread.push(format!("{p:?} {place:?}")) }
    } } }
    assert!(misread.is_empty(),"{} points misread: {}",misread.len(),misread.join(", "));
    let drum = prism(&disc([0.,0.,0.],[0.,0.,1.],8.),0.,30.).unwrap();
    let out = combined(&under,&drum,Op::Common,0.).unwrap();
    out.check(1e-9).unwrap();
    assert_eq!(out.faces().len(),3,"the drum's floor, its wall and the saddle over it");
    close(volume(&out),640.*PI,1e-9);
    let a: f64 = out.faces().iter().map(|f| area(&out,f)).sum();
    close(a,224.*PI+128.*PI/3.*(2.*2f64.sqrt()-1.),1e-9);
}

/// **A meeting crossing an edge that lies in the other surface cuts the edge there** (#885): a bar
/// screwed about `z` at its end pose, arranged with the patch its top edge screws into over the
/// roll. Each edge of the bar at that pose lies in the sheet it sweeps — its ruling at the roll's
/// end — and the plane of the face that was `x = 12`, now `y = −12`, holds its top edge so and
/// touches the sheet at that edge's foot `(0, −12, 11.5)`. The plane meets the sheet in that ruling
/// and in a cut through the foot (`blend::SheetCut`), the two crossing there in closed form: the
/// cut laid from the foot to the face's side edge, where the edge turned back by `Δ` stands at
/// `x = −12 tan(Δ/2)`, `z = 11.5 − 6Δ/2π`, and the top edge split at the foot — not the cut laid
/// to the face's corner and the edge left whole, the face's buried rest never parted from its top.
#[test]
fn a_meeting_crossing_an_edge_lying_in_the_other_surface_cuts_it_there() {
    use cad_kernel::build::{screwed,Profile,ProfileEdge};
    use cad_kernel::geom::{tolerance,Rigid};
    use cad_kernel::topo::{Edge,EdgeCurve};
    use cad_kernel::trajectory::{Screw,Trajectory};
    use cad_kernel::util::space::distance;
    use std::f64::consts::TAU;
    let tool = block([4.,-8.,-1.],[12.,8.,1.]);
    // a radian of the roll a radian of the turn, rising 6 a turn, over [−90°, 630°]
    let screw = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:6.};
    let roll = [-90f64.to_radians(),630f64.to_radians()];
    let m = Trajectory::Twist(screw).pose(roll[1]).unwrap();
    let end = tool.moved(&Rigid {r:m.r,t:m.p});
    // the top edge x = 12, z = 1 carried over the roll and a little past its ends and the roll's
    // (`swept::closed`'s patch): a triangle on it screwed, its one side on the edge kept
    let (s0,s1) = (roll[0]-0.05*(roll[1]-roll[0]),roll[1]+0.05*(roll[1]-roll[0]));
    let first = Trajectory::Twist(screw).pose(s0).unwrap();
    let corners = [[12.,-8.8,1.],[12.,8.8,1.],[20.,-8.8,1.]].map(|x| first.point(x));
    let triangle = Profile {origin:corners[0],normal:[0.,0.,1.],names:vec![vec!["sheet".into(),String::new(),String::new()]],
        loops:vec![(0..3).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%3]}).collect()]};
    let patch = screwed(&triangle,screw.origin,screw.axis,s1-s0,6.*(s1-s0)/TAU).unwrap()
        .filter_faces(|_,f| f.name == "sheet");
    let foot = [0.,-12.,11.5];
    let delta = 2.*(2f64/3.).atan();
    let side = [-8.,-12.,11.5-6.*delta/TAU];
    for tol in [tolerance(tool.size()),1e-6] {
        let c = arrangement(&[&end,&patch],tol).unwrap();
        let b = &c.b;
        let at = |p: [f64;3],q: [f64;3]| distance(p,q) <= 1e-6;
        let joins = |e: &Edge,p,q| {
            let [a,z] = e.v.map(|v| b.vertices()[v.index()].p);
            (at(a,p) && at(z,q)) || (at(a,q) && at(z,p))
        };
        // a cut of the sheet lying in the plane y = −12 (the plane x = −8 of the face beside it
        // holds a cut of its own)
        let cut = |e: &Edge| match &e.curve {
            EdgeCurve::Curve(c) if c.defined::<cad_kernel::blend::SheetCut>().is_some() => (c.point(0.5*(e.t[0]+e.t[1]))[1]+12.).abs() <= 1e-6,
            _ => false,
        };
        assert!(b.edges().iter().any(|e| cut(e) && joins(e,foot,side)),"at {tol:e}: no cut from the foot to the side edge");
        // the top edge in two at the foot, and not whole
        let (left,right) = ([-8.,-12.,11.5],[8.,-12.,11.5]);
        assert!(b.edges().iter().any(|e| joins(e,left,foot)) && b.edges().iter().any(|e| joins(e,foot,right)),"at {tol:e}: the top edge not split at the foot");
        assert!(!b.edges().iter().any(|e| joins(e,left,right)),"at {tol:e}: the top edge left whole");
        // the foot a vertex where the cut and the edge cross exactly
        assert!(b.vertices().iter().any(|v| distance(v.p,foot) <= 1e-9),"at {tol:e}: no vertex at the foot");
        assert!(!b.edges().iter().any(|e| cut(e) && joins(e,side,left)),"at {tol:e}: a cut laid to the face's corner");
    }
}

/// **A rim touching a wall at points given is read there, with no search** (#942 F3's class A
/// gate, no sweep in it): a drum of radius 2 standing in a channel whose two walls are a parabola
/// `y = ±(2 + (z − 1)²/4)` carried along `x` (a quadratic spline's extrusion), so its top rim
/// touches each wall at one point, `(0, ±2, 1)`, without crossing it — a double root no search
/// proves by a change of sign, and the search for where the circle meets the extrusion halves its
/// boxes until it runs out of them (as the bull nose's rim at a lean did against the sheet its
/// contact sweeps). Given the walls' meetings with the drum's top and side — the top's the ruling
/// through the point, the side's nothing but the point — and the two points where they touch, the
/// arrangement reads the rim there with no search: the drum `4π` and the channel `6 · 56/3` to the
/// rounding, each point a vertex. With nothing given (#962's 7) the rim lies in the top, whose
/// meeting with each wall is that ruling in closed form, and the circle touching the line is read
/// in closed form too: the same cells and vertices, the touch a tangency of the two.
#[test]
fn a_rim_touching_a_wall_at_points_given_is_read_there_with_no_search() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::build::{Profile,ProfileEdge};
    use cad_kernel::ssi::{intersect,Ssi};
    use cad_kernel::util::space::distance;
    let quad = |p: [[f64;3];3]| ProfileEdge::Spline(std::sync::Arc::new(
        cad_kernel::geom::BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],p.to_vec()).unwrap()));
    // the channel's section in the plane x = −3, carried to x = 3: each wall's spline from
    // (±3, −1) to (±3, 3), its middle pole (±1, 1), so y − 2 = (2s − 1)² and z = 4s − 1
    let at = |y: f64,z: f64| [-3.,y,z];
    let section = Profile {names:vec![],origin:at(0.,0.),normal:[1.,0.,0.],loops:vec![vec![
        quad([at(3.,-1.),at(1.,1.),at(3.,3.)]),ProfileEdge::Line {a:at(3.,3.),b:at(-3.,3.)},
        quad([at(-3.,3.),at(-1.,1.),at(-3.,-1.)]),ProfileEdge::Line {a:at(-3.,-1.),b:at(3.,-1.)}]]};
    let channel = prism(&section,0.,6.).unwrap();
    let drum = prism(&disc([0.;3],[0.,0.,1.],2.),0.,1.).unwrap();
    let domain = block([-5.;3],[5.;3]);
    let touches = vec![[0.,2.,1.],[0.,-2.,1.]];
    // each wall's meeting with the drum's top (the ruling through its point, in closed form) and
    // with its side (nothing but the point), and the point where the rim touches it
    let walls: Vec<_> = channel.faces().iter().filter(|f| f.surface.kind() == "extrusion").collect();
    assert_eq!(walls.len(),2,"two walls, each an extrusion");
    let side = drum.faces().iter().find(|f| f.surface.kind() == "cylinder").unwrap();
    let top = drum.faces().iter()
        .find(|f| f.surface.kind() == "plane" && f.surface.point([0.,0.])[2] > 0.5).unwrap();
    let mut given = Vec::new();
    for w in &walls {
        let on = |p: [f64;3]| distance(w.surface.point(w.surface.inverse(p)),p) <= 1e-12;
        let touch: Vec<_> = touches.iter().copied().filter(|&p| on(p)).collect();
        assert_eq!(touch.len(),1,"each wall touched at one point");
        let Ssi::Curves(ruling) = intersect(&top.surface,&w.surface,1e-9) else { panic!("its meeting") };
        let (t,c) = (top.surface.clone(),side.surface.clone());
        given.push(Given {surfaces:[t,w.surface.clone()],curves:ruling,touches:touch.clone()});
        given.push(Given {surfaces:[c,w.surface.clone()],curves:Vec::new(),touches:touch});
    }
    let c = arrangement_given(&domain,&[&drum,&channel],&given,1e-9)
        .unwrap_or_else(|e| panic!("the rim not read: {e}"));
    let all = [&domain,&drum,&channel];
    let inside = members(&c,&all,1e-9).unwrap();
    let cells = c.cells().unwrap();
    let held = |k: usize| -> f64 {
        (1..cells.len()).filter(|&i| inside[i][k]).map(|i| cells[i].volume).sum()
    };
    close(held(1),4.*std::f64::consts::PI,1e-12);
    close(held(2),112.,1e-12);
    for p in &touches {
        let off = c.b.vertices().iter().map(|v| distance(v.p,*p)).fold(f64::INFINITY,f64::min);
        assert!(off <= 1e-12,"the touch at {p:?} a vertex: {off:e} off");
    }
    // with nothing given the search for where the rim meets a wall cannot settle the touch, but
    // the rim lies in the drum's top, which meets each wall in closed form along the ruling through
    // the point (#962's 7): it is read there, where it crosses the ruling — the same cells, the
    // same vertices
    let c = arrangement_given(&domain,&[&drum,&channel],&[],1e-9)
        .unwrap_or_else(|e| panic!("the rim not read off the top's meeting: {e}"));
    let inside = members(&c,&all,1e-9).unwrap();
    let cells = c.cells().unwrap();
    let held = |k: usize| -> f64 {
        (1..cells.len()).filter(|&i| inside[i][k]).map(|i| cells[i].volume).sum()
    };
    close(held(1),4.*std::f64::consts::PI,1e-12);
    close(held(2),112.,1e-12);
    for p in &touches {
        let off = c.b.vertices().iter().map(|v| distance(v.p,*p)).fold(f64::INFINITY,f64::min);
        assert!(off <= 1e-12,"the touch at {p:?} a vertex: {off:e} off");
    }
}

/// **A given curve a face holds as two edges is laid as both** (#942 T1d-tori, a kernel gate with no
/// sweep in it): a sheet in the plane `z = 0`, its edge along the line `y = 0` notched between
/// `x = 0.5` and `x = 1.5`, so that line — one curve — is two of its edges, `x` in `[−1, 0.5]` and
/// `[1.5, 3]`, and a block below it whose face `y = 0` meets the sheet's plane in that line, given
/// as their meeting. A given curve that is an edge of either face is that edge, laid once (#942
/// F3); the face holding it as two, both are laid on the block's face — where the full turn's tube
/// held the start torus's rim as two edges, the end pose's chord between them, and the first alone
/// was laid, the torus was parted along half its rim and a piece of it reached round the rest.
#[test]
fn a_given_curve_a_face_holds_as_two_edges_is_laid_as_both() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::topo::{Coedge,EdgeCurve,Face,Pcurve,VertexId};
    let line = Curve::Line {p:[0.;3],d:[1.,0.,0.]};
    let mut sheet = Brep::editor();
    let corners: [[f64;2];8] = [[-1.,0.],[0.5,0.],[0.5,0.4],[1.5,0.4],[1.5,0.],[3.,0.],[3.,1.],[-1.,1.]];
    let vs: Vec<VertexId> = corners.iter().map(|&[x,y]| sheet.vertex([x,y,0.])).collect();
    let mut lp = Vec::new();
    for i in 0..corners.len() {
        let (a,b) = (corners[i],corners[(i+1)%corners.len()]);
        let len = (b[0]-a[0]).hypot(b[1]-a[1]);
        // (the two stretches along `y = 0` on the one line, at its own parameter, `x`)
        let (curve,t) = if a[1] == 0. && b[1] == 0. { (line.clone(),[a[0],b[0]]) }
            else { (Curve::Line {p:[a[0],a[1],0.],d:[(b[0]-a[0])/len,(b[1]-a[1])/len,0.]},[0.,len]) };
        let edge = sheet.edge(EdgeCurve::Curve(curve),t,[vs[i],vs[(i+1)%corners.len()]]);
        lp.push(Coedge {edge,reversed:false,pcurve:Pcurve::Line {a,b}});
    }
    let plane = Surface::Plane(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]));
    sheet.face(Face {surface:plane.clone(),reversed:false,loops:vec![lp],name:Default::default()});
    let sheet = sheet.finish();
    let below = block([-0.5,-1.,-1.],[2.5,0.,1.]);
    let wall = below.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::Plane(_)) && [[0.,0.,0.],[1.,0.,0.5]].iter().all(|&p| s.implicit(p).abs() < 1e-12))
        .expect("the block's face y = 0").clone();
    let given = Given {surfaces:[plane,wall.clone()],curves:vec![line.clone()],touches:vec![]};
    let domain = block([-2.,-2.,-2.],[4.,2.,2.]);
    let complex = arrangement_given(&domain,&[&sheet,&below],&[given],1e-9).expect("arranged");
    // the stretches of the line bounding a piece of the block's face
    let mut laid: Vec<[f64;2]> = Vec::new();
    for f in complex.b.faces().iter().filter(|f| f.surface == wall) {
        for c in f.loops.iter().flatten() {
            let e = &complex.b.edges()[c.edge.index()];
            if matches!(&e.curve,EdgeCurve::Curve(ec) if *ec == line) { laid.push([e.t[0].min(e.t[1]),e.t[0].max(e.t[1])]) }
        }
    }
    let covers = |x: f64| laid.iter().any(|&[a,b]| a < x && x < b);
    assert!(covers(0.) && covers(2.),"the line laid on the block's face over {laid:?}");
    assert!(!covers(1.),"nothing laid where the sheet is notched: {laid:?}");
}

/// **Two given curves one operand holds as edges cross on a face of another at a vertex they
/// share** (#942, the full turn's tumbling torus; a kernel gate with no sweep in it): a sheet of two
/// square faces standing through one another, in the planes `x = 0` and `y = 0`, its feet along the
/// lines `y` and `x` in the plane `z = 0`, and a block below whose top is that plane, given as each
/// face's meeting with it. Each foot is an edge of the sheet, laid on the top as that edge (#942
/// F3); the two cross at the origin, a point of the sheet's two faces and the top that no phase read
/// — an operand's edges are read against the others' faces, not one another — where the full
/// turn's tube, passing back over its own start late in the roll, crossed its start rim on the start
/// torus and the rim dangled there. Both are cut at the origin, and the top is parted into four.
#[test]
fn two_given_edges_of_one_operand_crossing_on_a_face_share_a_vertex() {
    use cad_kernel::util::space::distance;
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::topo::{Coedge,EdgeCurve,Face,Pcurve,VertexId};
    let mut sheet = Brep::editor();
    // a square standing on its foot, the line through the origin along `d`, up to `z = 1`
    let mut stand = |d: [f64;3],normal: [f64;3]| -> (Surface,Curve) {
        let foot = Curve::Line {p:[0.;3],d};
        let corners = [[-1.,0.],[1.,0.],[1.,1.],[-1.,1.]];
        let at = |[s,z]: [f64;2]| [d[0]*s,d[1]*s,z];
        let vs: Vec<VertexId> = corners.iter().map(|&c| sheet.vertex(at(c))).collect();
        let mut lp = Vec::new();
        for i in 0..4 {
            let (a,b) = (corners[i],corners[(i+1)%4]);
            let (pa,pb) = (at(a),at(b));
            let (curve,t) = if i == 0 { (foot.clone(),[-1.,1.]) }
                else { (Curve::Line {p:pa,d:[pb[0]-pa[0],pb[1]-pa[1],pb[2]-pa[2]]},[0.,1.]) };
            let edge = sheet.edge(EdgeCurve::Curve(curve),t,[vs[i],vs[(i+1)%4]]);
            lp.push(Coedge {edge,reversed:false,pcurve:Pcurve::Line {a,b}});
        }
        let plane = Surface::Plane(Frame::new([0.;3],normal,d));
        sheet.face(Face {surface:plane.clone(),reversed:false,loops:vec![lp],name:Default::default()});
        (plane,foot)
    };
    let (px,fx) = stand([1.,0.,0.],[0.,-1.,0.]);
    let (py,fy) = stand([0.,1.,0.],[1.,0.,0.]);
    drop(stand);
    let sheet = sheet.finish();
    let below = block([-1.,-1.,-1.],[1.,1.,0.]);
    let top = below.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::Plane(_)) && [[0.,0.,0.],[0.5,0.5,0.]].iter().all(|&p| s.implicit(p).abs() < 1e-12))
        .expect("the block's top z = 0").clone();
    let given = [Given {surfaces:[px,top.clone()],curves:vec![fx.clone()],touches:vec![]},
        Given {surfaces:[py,top.clone()],curves:vec![fy.clone()],touches:vec![]}];
    let domain = block([-2.,-2.,-2.],[2.,2.,2.]);
    let complex = arrangement_given(&domain,&[&sheet,&below],&given,1e-9).expect("arranged");
    let origin = complex.b.vertices().iter().map(|v| distance(v.p,[0.;3])).fold(f64::INFINITY,f64::min);
    assert!(origin <= 1e-12,"the feet's crossing a vertex: {origin:e} off");
    // each foot cut there: two edges of it, meeting at the origin
    for foot in [&fx,&fy] {
        let mut halves: Vec<[f64;2]> = complex.b.edges().iter()
            .filter(|e| matches!(&e.curve,EdgeCurve::Curve(c) if c == foot))
            .map(|e| [e.t[0].min(e.t[1]),e.t[0].max(e.t[1])]).collect();
        halves.sort_by(|a,b| a[0].total_cmp(&b[0]));
        halves.dedup_by(|a,b| (a[0]-b[0]).abs() <= 1e-12 && (a[1]-b[1]).abs() <= 1e-12);
        assert!(halves.len() == 2 && halves[0][1].abs() <= 1e-12 && halves[1][0].abs() <= 1e-12,
            "the foot {foot:?} cut at the origin: {halves:?}");
    }
    let quarters = complex.b.faces().iter().filter(|f| f.surface == top).count();
    assert_eq!(quarters,4,"the top parted into four by the feet");
}

/// **A face takes the index of a surface given it is the same as, in any frame** (#880, a kernel
/// gate with no sweep in it): a torus of radii 2 and ½ about `z`, and a block below the plane
/// `z = 0.3`, their meeting — the two circles of radii 1.6 and 2.4 there, off the torus's own seams
/// — given on the same torus written in another frame, its seam turned 0.7 rad about its axis, and
/// the circles so too. The torus's face is that surface to the tolerance (`ssi::same`), as `Shared::index`
/// reads a face against a surface given, and phase 0's class of it (`Arrangement::classed`, #994)
/// takes its index: the meeting laid is the given circles exactly. Taken only where a face was the
/// given surface exactly, the face was given an index of its own and its meeting searched again —
/// as the ring road's poses, turned about their own axes, lost the meetings given them: the 80°
/// tumbling torus judged wrong at one seam position, the full turn refused at every one but its
/// own (`swept_rings::the_tumbling_torus_comes_to_one_solid_wherever_its_start_poses_seam_stands`).
#[test]
fn a_face_takes_the_index_of_a_surface_given_it_is_the_same_as_in_any_frame() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::{Curve,Frame,Surface};
    use cad_kernel::topo::EdgeCurve;
    let ring = cad_kernel::build::torus([0.;3],[0.,0.,1.],2.,0.5).unwrap();
    let own = ring.faces().iter().find_map(|f| match &f.surface { Surface::Torus(f,..) => Some(*f),_ => None })
        .expect("the ring's face a torus");
    let x = [0.7f64.cos(),0.7f64.sin(),0.];
    assert!((own.x[0]-x[0]).abs()+(own.x[1]-x[1]).abs() > 0.1,"the given frame another than the face's");
    let (turned,h) = (Frame::new([0.;3],[0.,0.,1.],x),0.3);
    let below = block([-4.,-4.,-2.],[4.,4.,h]);
    let top = below.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::Plane(_)) && [[0.,0.,h],[1.,1.,h]].iter().all(|&p| s.implicit(p).abs() < 1e-12))
        .expect("the block's face z = 0.3").clone();
    let circles: Vec<Curve> = [1.6,2.4].iter().map(|&r| Curve::Circle(Frame::new([0.,0.,h],[0.,0.,1.],x),r)).collect();
    let given = Given {surfaces:[Surface::Torus(turned,2.,0.5),top],curves:circles.clone(),touches:vec![]};
    let domain = block([-3.;3],[3.;3]);
    let complex = arrangement_given(&domain,&[&ring,&below],&[given],1e-9).expect("arranged");
    for c in &circles {
        assert!(complex.b.edges().iter().any(|e| matches!(&e.curve,EdgeCurve::Curve(ec) if ec == c)),
            "the given circle {c:?} laid as given");
    }
    // the ring above the plane and below it, the rest of the block in the domain, the domain
    // above it and the domain under the block: by Pappus, the tube's segment over `z = 0.3` turned about the axis at radius 2
    let v = volumes(&complex);
    let tau = std::f64::consts::TAU;
    let (above,ring) = (tau*2.*(0.25*0.6f64.acos()-0.3*0.4),tau*2.*std::f64::consts::PI*0.25);
    let (lower,upper) = (36.*2.3,36.*2.7);
    assert_eq!(v.len(),5,"{v:?}");
    let mut v = v; v.sort_by(f64::total_cmp);
    let mut want = [above,ring-above,upper-above,lower-(ring-above),36.]; want.sort_by(f64::total_cmp);
    for (got,want) in v.iter().zip(want) { close(*got,want,1e-6) }
}

/// **A sheet tangent to a face at the tolerance is ordered round its rim by a step in** (#942, a
/// kernel gate with no sweep in it): the sheet `z = a x + x²/2` over `x` in `[0, 1.6]`, a quadratic
/// B-spline, its rim `x = 0` on the plane `z = 0`, the top of a block below it, and that line given
/// as their meeting. At its rim it leans under the plane by `a = 2e-4` — twice `TANGENT`, past which
/// a fitted surface's way in was read at first order — and its curvature brings it back across the
/// plane `2a` along, having stood under it by `a²/2 = 2e-8` at most: at a tolerance of 1e-5 it is
/// tangent to the plane, and the wedge between them a cell, the region under the sheet. Ordered at
/// first order, the sheet stood on the block's side of the plane round its rim and the wedge was
/// one cell with the rest of the space above — as the 80° tumbling torus's sheet, its normal read
/// 2e-4 off beside a corner of its pieces, was put inside the torus along a short edge of its touch
/// when the torus's seam crossed the touch there, and three cells were one (brep-bench's
/// `swept/tumbling-torus` at any spelling but one of its observer's origin).
#[test]
fn a_sheet_tangent_to_a_face_at_the_tolerance_is_ordered_round_its_rim_by_a_step_in() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::nurbs::Net;
    let (a,l) = (-2e-4,1.6);
    let z = |x: f64| a*x+0.5*x*x;
    // (a quadratic over [0, l] exactly: its middle pole where the tangents at its ends meet)
    let column = |y: f64| vec![[0.,y,0.],[0.5*l,y,0.5*l*a],[l,y,z(l)]];
    let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],(0..3).map(|i| vec![column(-2.)[i],column(2.)[i]]).collect(),None);
    let sheet = cad_kernel::build::sheet(net).unwrap();
    let below = block([-2.,-2.,-2.],[2.,2.,0.]);
    let top = below.faces().iter().map(|f| &f.surface)
        .find(|s| matches!(s,Surface::Plane(_)) && [[0.,0.,0.],[1.,1.,0.]].iter().all(|&p| s.implicit(p).abs() < 1e-12))
        .expect("the block's face z = 0").clone();
    let rim = Curve::Line {p:[0.;3],d:[0.,1.,0.]};
    let given = Given {surfaces:[top,sheet.faces()[0].surface.clone()],curves:vec![rim],touches:vec![]};
    let domain = block([-1.;3],[1.;3]);
    let complex = arrangement_given(&domain,&[&below,&sheet],&[given],1e-5).expect("arranged");
    // the wedge under the sheet over 0 ≤ x ≤ 1, |y| ≤ 1: 2 (1/6 + a/2)
    let wedge = 2.*(1./6.+0.5*a);
    let v = volumes(&complex);
    assert_eq!(v.len(),3,"the block's half, the wedge under the sheet and the rest: {v:?}");
    for (got,want) in v.iter().zip([wedge,4.-wedge,4.]) { close(*got,want,1e-6) }
}

/// **A run of an edge along a given meeting is read there by construction** (#990's rule, its
/// meeting's curve lying along the edge for a stretch of it): a drum's top rim, a circle closed at
/// a seam the meeting misses, and a cone flaring out from a quarter of it — a rational net whose
/// rim is that quarter, given as the cone's meeting with the drum's top and its side. The rim runs
/// along the cone for the quarter, which no search reads but piece by piece (the bull-nose carried
/// along a spline: its mill's top rim along its sheet's start rim for half a turn, 37 s of a
/// search's runs): read off the meeting with no search, its ends are where the rim is cut, to the
/// rounding, and the cone, parting nothing, leaves the drum and the rest of the box.
#[test]
fn an_edge_running_along_a_given_meeting_for_a_stretch_is_cut_at_its_ends() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::Curve;
    use cad_kernel::nurbs::Net;
    use cad_kernel::util::space::distance;
    let drum = prism(&disc([0.;3],[0.,0.,1.],2.),0.,1.).unwrap();
    // the quarter from 135° to 225°, a rational quadratic: its middle pole where its end
    // tangents meet, weighed by the cosine of half its sweep; the cone's radius one more a unit up
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let at = |rho: f64,z: f64| [[-rho*h,rho*h,z],[-rho*2f64.sqrt(),0.,z],[-rho*h,-rho*h,z]];
    let (lo,hi) = (at(2.,1.),at(3.,2.));
    let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],(0..3).map(|i| vec![lo[i],hi[i]]).collect(),Some(vec![vec![1.,1.],vec![h,h],vec![1.,1.]]));
    let quarter = Curve::BSpline(std::sync::Arc::new(net.column(0)));
    let cone = cad_kernel::build::sheet(net).unwrap();
    let face = |kind: &str,z: f64| drum.faces().iter().find(|f| f.surface.kind() == kind && (kind != "plane" || f.surface.implicit([0.,0.,z]).abs() < 1e-12))
        .unwrap_or_else(|| panic!("the drum's {kind}")).surface.clone();
    let given: Vec<Given> = [face("plane",1.),face("cylinder",0.)].into_iter()
        .map(|s| Given {surfaces:[s,cone.faces()[0].surface.clone()],curves:vec![quarter.clone()],touches:Vec::new()}).collect();
    let domain = block([-4.,-4.,-1.],[4.,4.,3.]);
    let m = cad_kernel::util::meter::Meter::new(cad_kernel::util::meter::Budget::UNLIMITED);
    let complex = cad_kernel::util::meter::within(&m,|| arrangement_given(&domain,&[&drum,&cone],&given,1e-7))
        .unwrap_or_else(|e| panic!("not arranged: {e}"));
    // no circle searched against the cone: the rims are read off the meeting given (the top's) or
    // stand clear of it (the bottom's)
    assert_eq!(m.crossings("circle","bspline"),[0,0],"a rim searched against the cone");
    for p in [[-2.*h,2.*h,1.],[-2.*h,-2.*h,1.]] {
        let off = complex.b.vertices().iter().map(|v| distance(v.p,p)).fold(f64::INFINITY,f64::min);
        assert!(off <= 1e-12,"the rim cut {off:e} from the quarter's end {p:?}");
    }
    let mut v = volumes(&complex);
    v.sort_by(f64::total_cmp);
    assert_eq!(v.len(),2,"the drum and the rest of the box: {v:?}");
    let drum_volume = 4.*std::f64::consts::PI;
    close(v[0],drum_volume,1e-9);
    close(v[1],256.-drum_volume,1e-9);
}

/// **An edge leaving a point its face's meeting with another passes through is read there by
/// construction** (#942, the ring's ends kept; a kernel gate with no sweep in it): the sheet
/// `(u + v² + k v³, v, u + k v³)` lies in `z = x − y²`, which meets the plane `z = 0` in the parabola
/// `x = y²`, given; its edge `u = 0` leaves the parabola's point at the origin and stands off the
/// plane by `k v³` alone — within the meeting's reach of it (`ON_CURVE` tolerances) for a run of
/// 0.04 of its length. Read against the plane, that run is the touch at the end, and the rest of the
/// edge is searched past it: the edge meets the plane at its end alone, laid whole, and the plane
/// parts the box in two with the sheet left in one of them.
#[test]
fn an_edge_leaving_a_point_of_a_given_meeting_and_hugging_the_face_is_read_at_its_end() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::Curve;
    use cad_kernel::nurbs::{BSpline,Net};
    use cad_kernel::topo::EdgeCurve;
    let (k,c) = (1e-5,0.5);
    // (the cubic's Bernstein poles in `v`, linear in `u`)
    let column = |u: f64| -> Vec<[f64;3]> { vec![[u,0.,u],[u,1./3.,u],[u+1./3.,2./3.,u+c/3.],[u+1.+k,1.,u+k+c]] };
    let net = Net::of(1,3,vec![0.,0.,1.,1.],vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![column(0.),column(1.)],None);
    let rim = net.row(0);
    let sheet = cad_kernel::build::sheet(net).unwrap();
    // (`z = c y²` over `y` in [−1, 2], quadratic in `y`)
    let face = cad_kernel::build::sheet(Net::of(1,2,vec![0.,0.,1.,1.],vec![0.,0.,0.,1.,1.,1.],vec![vec![[-1.,-1.,c],[-1.,0.5,-2.*c],[-1.,2.,4.*c]],vec![[2.,-1.,c],[2.,0.5,-2.*c],[2.,2.,4.*c]]],None)).unwrap();
    let (a,b) = (-1.,1.4);
    let parabola = Curve::BSpline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],
        vec![[a*a,a,c*a*a],[a*b,0.5*(a+b),c*a*b],[b*b,b,c*b*b]]).unwrap()));
    let given = Given {surfaces:[face.faces()[0].surface.clone(),sheet.faces()[0].surface.clone()],curves:vec![parabola],touches:Vec::new()};
    let domain = block([-0.5,-0.5,-0.5],[1.5,1.2,1.5]);
    let complex = arrangement_given(&domain,&[&face,&sheet],&[given],1e-7).expect("arranged");
    // the rim laid whole, from the origin out, cut nowhere along it
    let laid: Vec<[f64;2]> = complex.b.edges().iter().filter_map(|e| match &e.curve {
        EdgeCurve::Curve(Curve::BSpline(c)) if **c == rim => Some(e.t),
        _ => None,
    }).collect();
    assert_eq!(laid.len(),1,"the rim laid as {laid:?}");
    assert!(laid[0][0].abs() < 1e-12 && (laid[0][1]-1.).abs() < 1e-12,"{laid:?}");
    assert_eq!(complex.cells().unwrap().len(),3);
}

/// **An edge crossing a given meeting steeply is read off it, with no search** (#1077, a kernel
/// gate with no sweep in it): the sheet `z = x − y²`, a net quadratic across it and linear along
/// it, cuts a block `[−2, 2] × [−1, 1] × [−1.5, 0]`, every meeting of theirs given — the parabolas
/// `x = y²` in its top and `x = y² − 1.5` in its bottom, the lines `x = z + 1` in its sides `y = ±1`,
/// and none in its ends `x = ±2`, which the sheet passes clear of within them; and the domain's
/// likewise. Each edge of the block
/// crosses a parabola steeply where it crosses one at all, and passes the others far off: an edge
/// meets the sheet only on the meeting, so the search reads it only near a curve of it, and not
/// where it crosses one steeply — there the crossing's polish is the reading. No edge is searched
/// against the sheet or the sheet's against the block, the crossings are vertices to the rounding,
/// and the block is cut in `∫∫ (y² + z + 2) dz dy = 4.75` and the rest.
#[test]
fn an_edge_crossing_a_given_meeting_steeply_is_read_off_it_with_no_search() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::geom::{BSpline,Curve};
    use cad_kernel::nurbs::Net;
    use cad_kernel::util::space::distance;
    // (the sheet's quadratic Bernstein poles across it, at each end along it)
    let poles = |u: f64| [[u+2.25,-1.5,u],[u-2.25,0.,u],[u+2.25,1.5,u]];
    let (a,b) = (poles(-3.),poles(3.));
    let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],(0..3).map(|i| vec![a[i],b[i]]).collect(),None);
    let sheet = cad_kernel::build::sheet(net).unwrap();
    let s = sheet.faces()[0].surface.clone();
    let solid = block([-2.,-1.,-1.5],[2.,1.,0.]);
    let domain = block([-4.,-1.25,-2.5],[4.,1.25,1.]);
    let face = |b: &Brep,p: [f64;3]| b.faces().iter().find(|f| f.surface.implicit(p).abs() < 1e-12 && f.surface.kind() == "plane")
        .unwrap_or_else(|| panic!("a face through {p:?}")).surface.clone();
    // (the sheet's meeting with the plane `z = c` over `y` in [−w, w], and with the plane `y = c`)
    let parabola = |z: f64,w: f64| Curve::BSpline(std::sync::Arc::new(BSpline::new(2,vec![0.,0.,0.,1.,1.,1.],
        vec![[w*w+z,-w,z],[-w*w+z,0.,z],[w*w+z,w,z]]).unwrap()));
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let side = |y: f64| Curve::Line {p:[y*y,y,0.],d:[h,0.,h]};
    let given: Vec<Given> = [
        (face(&solid,[0.,0.,0.]),vec![parabola(0.,1.)]),(face(&solid,[0.,0.,-1.5]),vec![parabola(-1.5,1.)]),
        (face(&solid,[0.,1.,-1.]),vec![side(1.)]),(face(&solid,[0.,-1.,-1.]),vec![side(-1.)]),
        (face(&solid,[2.,0.,-1.]),vec![]),(face(&solid,[-2.,0.,-1.]),vec![]),
        (face(&domain,[0.,0.,1.]),vec![parabola(1.,1.25)]),(face(&domain,[0.,0.,-2.5]),vec![parabola(-2.5,1.25)]),
        (face(&domain,[0.,1.25,0.]),vec![side(1.25)]),(face(&domain,[0.,-1.25,0.]),vec![side(-1.25)]),
        (face(&domain,[4.,0.,0.]),vec![]),(face(&domain,[-4.,0.,0.]),vec![]),
    ].into_iter().map(|(f,curves)| Given {surfaces:[f,s.clone()],curves,touches:Vec::new()}).collect();
    let m = cad_kernel::util::meter::Meter::new(cad_kernel::util::meter::Budget::UNLIMITED);
    let complex = cad_kernel::util::meter::within(&m,|| arrangement_given(&domain,&[&solid,&sheet],&given,1e-9))
        .unwrap_or_else(|e| panic!("not arranged: {e}"));
    assert_eq!(m.crossings("line","bspline"),[0,0],"a block's edge searched against the sheet");
    assert_eq!(m.crossings("bspline","plane"),[0,0],"a sheet's rim searched against the block");
    for p in [[1.,1.,0.],[1.,-1.,0.],[-0.5,1.,-1.5],[-0.5,-1.,-1.5]] {
        let off = complex.b.vertices().iter().map(|v| distance(v.p,p)).fold(f64::INFINITY,f64::min);
        assert!(off <= 1e-12,"the crossing {p:?} a vertex {off:e} off");
    }
    let all = [&domain,&solid,&sheet];
    let inside = members(&complex,&all,1e-9).unwrap();
    let cells = complex.cells().unwrap();
    let mut held: Vec<f64> = (1..cells.len()).filter(|&i| inside[i][1]).map(|i| cells[i].volume).collect();
    held.sort_by(f64::total_cmp);
    assert_eq!(held.len(),2,"the block in two: {held:?}");
    close(held[0],4.75,1e-9);
    close(held[1],7.25,1e-9);
}

/// `(t² + z, t, z)` over `t` in `[−1.25, 1.25]`, its points counted as they are read — but those
/// its own answers read (`CurveDefinition`).
#[derive(Clone,Debug)]
struct Counted { z: f64,read: std::sync::Arc<std::sync::atomic::AtomicUsize> }

impl PartialEq for Counted { fn eq(&self,o: &Counted) -> bool { self.z == o.z } }

impl Counted {
    const SPAN: [f64;2] = [-1.25,1.25];
    fn at(&self,t: f64) -> [f64;3] { [t*t+self.z,t,self.z] }
}

impl cad_kernel::geom::CurveDefinition for Counted {
    fn kind(&self) -> &'static str { "parabola" }
    fn whose(&self) -> &'static str { "a parabola's" }
    fn d2(&self,t: f64) -> ([f64;3],[f64;3],[f64;3]) {
        self.read.fetch_add(1,std::sync::atomic::Ordering::Relaxed);
        (self.at(t),[2.*t,1.,0.],[2.,0.,0.])
    }
    fn enclose(&self,[t0,t1]: [f64;2]) -> cad_kernel::enclose::Patch<1> {
        use cad_kernel::util::interval::Iv;
        let t = Iv::new(t0,t1);
        cad_kernel::enclose::Patch {at:[t*t+Iv::point(self.z),t,Iv::point(self.z)],d:[[Iv::point(2.)*t,Iv::point(1.),Iv::point(0.)]],proved:true}
    }
    fn domain(&self) -> Option<[f64;2]> { Some(Self::SPAN) }
    fn period(&self) -> Option<f64> { None }
    fn breaks(&self,_: [f64;2]) -> Vec<f64> { vec![] }
    fn bounds(&self,[t0,t1]: [f64;2]) -> cad_kernel::geom::Box3 {
        let far = t0.abs().max(t1.abs());
        ([self.z,t0,self.z],[far*far+self.z,t1,self.z])
    }
    fn speed(&self) -> f64 { 7.25f64.sqrt() }
    fn inverse(&self,p: [f64;3]) -> f64 {
        // the nearest of the roots of `2 (t² + z − x) t + t − y`, by Newton from the nearest of many
        let far = |t: f64| cad_kernel::util::space::distance(self.at(t),p);
        let mut t = (0..=64).map(|k| -1.25+2.5*k as f64/64.).min_by(|a,b| far(*a).total_cmp(&far(*b))).unwrap();
        for _ in 0..40 {
            let (f,d) = (2.*(t*t+self.z-p[0])*t+t-p[1],6.*t*t+2.*(self.z-p[0])+1.);
            if !(d > 0.) { break }
            t = (t-f/d).clamp(-1.25,1.25);
        }
        t
    }
    fn moved(&self,_: &cad_kernel::geom::Rigid) -> cad_kernel::geom::Curve { unreachable!("nothing here is moved") }
    fn reflected(&self,_: &cad_kernel::geom::Rigid) -> Result<cad_kernel::geom::Curve,cad_kernel::KernelError> { unreachable!("nor reflected") }
}

/// **A given meeting is sampled once for all the edges read against it** (#1041, direction 2; a
/// kernel gate with no sweep in it): the sheet `z = x − y²` cuts prisms of 12 and of 96 sides, its
/// meetings with their top and bottom given as curves that count their readings. Every edge of the
/// top is read against the sheet, off the one parabola it can meet it on. Sampled again for each,
/// a side more reads the two parabolas 513 times each; sampled once, it reads them only to see
/// whether its edges run along them and to polish their own crossings. Each prism is cut in two.
#[test]
fn a_given_meeting_is_sampled_once_for_all_the_edges_read_against_it() {
    use cad_kernel::{boolean::arrangement_given,topo::Given};
    use cad_kernel::build::{Profile,ProfileEdge};
    use cad_kernel::geom::{Curve,Defined};
    use cad_kernel::nurbs::Net;
    use std::sync::{atomic::{AtomicUsize,Ordering::Relaxed},Arc};
    // (the sheet's quadratic Bernstein poles across it, at each end along it)
    let poles = |u: f64| [[u+2.25,-1.5,u],[u-2.25,0.,u],[u+2.25,1.5,u]];
    let (a,b) = (poles(-3.),poles(3.));
    let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],(0..3).map(|i| vec![a[i],b[i]]).collect(),None);
    let sheet = cad_kernel::build::sheet(net).unwrap();
    let domain = block([-4.,-1.25,-2.5],[4.,1.25,1.]);
    let readings = |n: usize| {
        let at = |k: usize| { let th = std::f64::consts::TAU*(k as f64+0.3)/n as f64; [0.5+th.cos(),th.sin(),0.] };
        let sides = (0..n).map(|k| ProfileEdge::Line {a:at(k),b:at((k+1)%n)}).collect();
        let solid = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![sides]},-1.5,0.).unwrap();
        let read = Arc::new(AtomicUsize::new(0));
        let given: Vec<Given> = [0.,-1.5].into_iter().map(|z| {
            let f = solid.faces().iter().find(|f| f.surface.implicit([0.,0.,z]).abs() < 1e-12 && f.surface.implicit([1.,0.3,z]).abs() < 1e-12).unwrap();
            Given {surfaces:[f.surface.clone(),sheet.faces()[0].surface.clone()],
                curves:vec![Curve::Defined(Defined::new(Counted {z,read:read.clone()}))],touches:Vec::new()}
        }).collect();
        let complex = arrangement_given(&domain,&[&solid,&sheet],&given,1e-9).unwrap_or_else(|e| panic!("not arranged: {e}"));
        let v = volumes(&complex);
        assert_eq!(v.len(),4,"the prism in two, and the rest: {v:?}");
        read.load(Relaxed)
    };
    let (few,many) = (readings(12),readings(96));
    assert!(many-few < 84*513,"{few} readings of the meetings against 12 sides, {many} against 96");
}
