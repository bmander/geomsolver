//! **A sheet's cuts, traced in the sweep's coordinates** (`swept::cuts::cuts`): where a candidate
//! sheet's burial changes, landed on and followed by its witness's closed-form equations — a face
//! swept at an instant, an edge swept, a face posed at an end (docs/exact-sheets-plan.md, N2–N3).
use cad_kernel::swept::cuts::{Partner,Tracing,cuts};
use cad_kernel::swept::member::{Solid,Swept};
use cad_kernel::swept::smooth::Smooth;
use cad_kernel::trajectory::{Screw,Trajectory};

/// A unit ball slid four along x a unit a unit of the roll, past a block whose floor stands at
/// `z = 0.3`: the floor is buried inside a stadium, `|y| < ρ` over `x ∈ [0, 4]` and a disc of
/// radius `ρ = √(1 − 0.3²)` about either end. Its cuts are the stadium's edge: its two sides on
/// the ball's wall, each point held at the instant `x`, and its two half circles on the ball posed
/// at the start and at the end — each on its circle to the solve, not to a reading in space.
#[test]
fn a_ball_slid_past_a_floor_cuts_it_round_a_stadium() {
    let tool = cad_kernel::build::sphere([0.;3],[0.,0.,1.],1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU});
    let roll = [0.,4.];
    let tol = 1e-7;
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let swept = Swept::new(&solid,&path,roll);
    let read = Smooth::read(&tool,tol).unwrap();
    let block = cad_kernel::build::block([-2.,-2.,0.3],[6.,2.,2.]).unwrap();
    let blocks = [block];
    let block = &blocks[0];
    let ctx = Tracing::new(&read,&swept,roll,&blocks,tol,&|_,_| None);
    let cut = cuts(&ctx,1e-5,8,256,&|_,_| false).unwrap();
    let rho = (1.-0.09f64).sqrt();
    let (mut wall,mut start,mut end) = (0.,0.,0.);
    for c in &cut {
        let floor = block.faces()[c.sheet.1].surface.normal([0.;2]).unwrap();
        assert!(floor[2].abs() > 1.-1e-12,"a cut off the floor: {c:?}");
        let len: f64 = c.pts.windows(2).map(|w| cad_kernel::util::space::distance(w[0],w[1])).sum();
        for (p,&s) in c.pts.iter().zip(&c.instants) {
            assert!((p[2]-0.3).abs() < 1e-12,"{p:?}");
            match c.partner {
                Partner::Wall {..} => assert!((p[1].abs()-rho).abs() < 1e-8 && (p[0]-s).abs() < 1e-8,"{p:?} at {s}"),
                Partner::Pose {end:e,..} => {
                    let x = p[0]-roll[e];
                    assert!(((x*x+p[1]*p[1]).sqrt()-rho).abs() < 1e-8 && x*(e as f64*2.-1.) >= -1e-8,"{p:?} posed at {e}: {:?} {:?} of {}",c.ends,&c.pts[c.pts.len()-3..],c.pts.len());
                }
                Partner::Fan {..} => panic!("a ball has no sharp edge: {c:?}"),
            }
        }
        // (the cut laid as a curve, read between its points: on the stadium's edge to the tolerance)
        let curve = c.curve.as_ref().unwrap_or_else(|| panic!("a cut laid as a curve: {:?} {:?} {:?}",c.partner,c.pts.len(),c.pts.windows(2).map(|w| cad_kernel::util::space::distance(w[0],w[1])).fold(f64::INFINITY,f64::min)));
        let [t0,t1] = cad_kernel::geom::curve_domain(curve).unwrap();
        for k in 0..=64 {
            let p = curve.point(t0+(t1-t0)*k as f64/64.);
            let off = match c.partner {
                Partner::Wall {..} => (p[1].abs()-rho).abs(),
                Partner::Pose {end:e,..} => { let x = p[0]-roll[e]; ((x*x+p[1]*p[1]).sqrt()-rho).abs() }
                Partner::Fan {..} => unreachable!(),
            };
            assert!(off <= tol && (p[2]-0.3).abs() <= tol,"{p:?} stands {off:e} off the stadium");
        }
        match c.partner { Partner::Wall {..} => wall += len,Partner::Pose {end:0,..} => start += len,_ => end += len }
    }
    // (the sides and the half circles whole, to the polylines' chords)
    let half = std::f64::consts::PI*rho;
    assert!((wall-8.).abs() < 1e-9 && (start-half).abs() < 1e-2 && (end-half).abs() < 1e-2,"{wall} {start} {end}: {cut:?}");
}

/// A missing motion bound cannot silently discard a trim event.
#[test]
fn an_unbounded_depth_is_not_a_clear_node() {
    use cad_kernel::trajectory::{Motion,Path};
    #[derive(Debug)]
    struct Unbounded;
    impl Path for Unbounded {
        fn at(&self,_: f64) -> Result<Motion,cad_kernel::KernelError> { Ok(Motion::identity()) }
    }
    let path = Trajectory::General(std::sync::Arc::new(Unbounded));
    let tool = cad_kernel::build::block([0.;3],[1.;3]).unwrap();
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,1.]);
    let read = Smooth::read(&tool,1e-9).unwrap();
    let ctx = Tracing::new(&read,&swept,[0.,1.],std::slice::from_ref(&tool),1e-9,&|_,_| None);
    assert!(cuts(&ctx,1e-7,2,2,&|_,_| false).is_err());
}

/// The only burial is a circle wholly inside one former lattice cell.
/// No vertex, edge or centre of the face lies inside the circle.
#[test]
fn a_closed_contour_is_seeded_at_its_interior_turns() {
    let p = [0.417,0.593,0.];
    let tool = cad_kernel::build::sphere(p,[0.,1.,0.],0.02).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.001,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,1.]);
    let read = Smooth::read(&tool,1e-9).unwrap();
    let sheets = [cad_kernel::build::block([-4.,-4.,1.012],[4.,4.,4.]).unwrap()];
    let ctx = Tracing::new(&read,&swept,[0.,1.],&sheets,1e-9,&|_,_| None);
    let cs = cuts(&ctx,1e-7,1,2,&|_,_| false).unwrap();
    assert_eq!(cs.len(),1);
    let c = &cs[0];
    assert!(c.closed && c.curve.is_some());
    assert!(matches!(c.partner,Partner::Pose {end:1,..}));
    for x in &c.pts {
        assert!(((x[0]-p[0]).hypot(x[1]-p[1])-0.016).abs() < 1e-9);
    }
}

/// The static drum slides along its flank. A box turned about its edge
/// sweeps the disc out to its opposite edge, a fan at radius √2.
#[test]
fn a_drum_and_a_tumbled_box_cut_transverse_planes_in_circles() {
    use cad_kernel::build::{block,disc,prism};
    let z = [0.,0.,1.];
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:z,ratio:1.,advance:0.});
    let roll = [0.,std::f64::consts::TAU];
    let sheets = [block([-4.,-4.,0.5],[4.,4.,5.]).unwrap()];
    for (tool,r) in [(prism(&disc([0.;3],z,1.),0.,1.).unwrap(),1.),
                     (block([0.;3],[1.;3]).unwrap(),2_f64.sqrt())] {
        let solid = Solid::new(&tool,0.02,1.).unwrap();
        let swept = Swept::new(&solid,&path,roll);
        let read = Smooth::read(&tool,1e-9).unwrap();
        let ctx = Tracing::new(&read,&swept,roll,&sheets,1e-9,&|_,_| None);
        let cs = cuts(&ctx,1e-7,1,2,&|k,fi| sheets[k].faces()[fi].surface.frame().z[2].abs() < 0.99).unwrap();
        assert_eq!(cs.len(),1);
        assert!(cs[0].closed);
        assert_eq!(matches!(cs[0].partner,Partner::Fan {..}),r > 1.);
        for (&x,&s) in cs[0].pts.iter().zip(&cs[0].instants) {
            assert!((x[0].hypot(x[1])-r).abs() < 1e-12);
            let q = path.pose(s).unwrap().inverse().point(x);
            if r > 1. { assert!((q[0]-1.).abs()+(q[1]-1.).abs() < 1e-12) }
        }
    }
}

/// The two balls are disjoint. Their swept stadiums overlap. The
/// junctions on the floor meet carriers at two *different* instants.
#[test]
fn a_competing_witness_takes_over_at_the_same_vertex() {
    use cad_kernel::boolean::{combined,Op};
    let z = [0.,0.,1.];
    let ball = |c| cad_kernel::build::sphere(c,z,1.).unwrap();
    let tool = combined(&ball([0.;3]),&ball([3.,1.,0.]),Op::Union,0.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,5.]);
    let read = Smooth::read(&tool,1e-8).unwrap();
    let sheets = [cad_kernel::build::block([-2.,-2.,0.3],[10.,3.,2.]).unwrap()];
    let ctx = Tracing::new(&read,&swept,[0.,5.],&sheets,1e-8,&|_,_| None);
    let cs = cuts(&ctx,1e-7,1,2,&|_,_| false).unwrap();
    let rho = 0.91_f64.sqrt();
    let switches = [[3.-(0.91-(1.-rho).powi(2)).sqrt(),rho,0.3],
                    [5.+(0.91-(1.-rho).powi(2)).sqrt(),1.-rho,0.3]];
    for p in switches {
        let near = |q| cad_kernel::util::space::distance(p,q) < 1e-7;
        let ends: Vec<_> = cs.iter().flat_map(|c| [0,c.pts.len()-1].map(|i| (c.pts[i],c.instants[i])))
            .filter(|(q,_)| near(*q)).collect();
        assert_eq!(ends.len(),2,"{p:?} {ends:?}");
        assert!((ends[0].1-ends[1].1).abs() > 1.);
    }
    for p in cs.iter().flat_map(|c| &c.pts) {
        for (x,y) in [(0.,0.),(3.,1.)] {
            assert!((p[0]-(p[0]).clamp(x,x+5.)).hypot(p[1]-y) >= rho-1e-7,"{p:?}");
        }
    }
}

#[test]
fn a_tangent_slide_gives_both_images_without_splitting_the_floor() {
    let tool = cad_kernel::build::sphere([0.;3],[0.,1.,0.],1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,4.]);
    let read = Smooth::read(&tool,1e-9).unwrap();
    let sheets = [cad_kernel::build::block([-2.,-2.,1.],[6.,2.,2.]).unwrap()];
    let ctx = Tracing::new(&read,&swept,[0.,4.],&sheets,1e-9,&|_,_| None);
    let result = cad_kernel::swept::cuts::contours(&ctx,1e-7,2,&|_,_| false).unwrap();
    assert!(result.cuts.is_empty());
    assert_eq!(result.touches.len(),1);
    let t = &result.touches[0];
    assert_eq!(t.instants,[0.,4.]);
    for i in 0..2 {
        let p = sheets[t.sheet.0].faces()[t.sheet.1].surface.point(t.uv[i]);
        let q = tool.faces()[t.face].surface.point(t.foot[i]);
        assert!(cad_kernel::util::space::distance(p,path.pose(t.instants[i]).unwrap().point(q)) < ctx.tol);
    }
}

/// A transverse section of the translated drum is internal to the
/// floor. This exercises the general chart pair search, with neither
/// the ball quadratic nor the complete-turn reduction available.
#[test]
fn a_small_cylindrical_cut_is_found_without_a_trim_crossing() {
    let p = [0.417,0.593,0.];
    let z = [0.,0.,1.];
    let tool = cad_kernel::build::prism(&cad_kernel::build::disc(p,z,0.02),0.,1.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:z,ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.001,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,1.]);
    let read = Smooth::read(&tool,1e-9).unwrap();
    let sheets = [cad_kernel::build::block([-4.,-4.,1.012],[4.,4.,4.]).unwrap()];
    let ctx = Tracing::new(&read,&swept,[0.,1.],&sheets,1e-9,&|_,_| None);
    let cs = cuts(&ctx,1e-7,1,2,&|_,_| false).unwrap();
    assert_eq!(cs.len(),1);
    let c = &cs[0];
    assert!(c.closed && c.curve.is_some());
    for x in &c.pts {
        assert!(((x[0]-p[0]).hypot(x[1]-p[1])-0.02).abs() < ctx.tol);
    }
}

#[test]
fn a_slide_ending_at_the_floor_has_a_single_touch() {
    let z = [0.,0.,1.];
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:z,ratio:0.,advance:std::f64::consts::TAU});
    let tool = cad_kernel::build::sphere([0.;3],[0.,1.,0.],1.).unwrap();
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,1.]);
    let read = Smooth::read(&tool,1e-9).unwrap();
    let sheets = [cad_kernel::build::block([-2.,-2.,2.],[2.,2.,3.]).unwrap()];
    let ctx = Tracing::new(&read,&swept,[0.,1.],&sheets,1e-9,&|_,_| None);
    let result = cad_kernel::swept::cuts::contours(&ctx,1e-7,2,&|_,_| false).unwrap();
    assert!(result.cuts.is_empty());
    assert_eq!(result.touches.len(),1);
    let t = &result.touches[0];
    assert_eq!(t.instants,[1.,1.]);
    assert_eq!(t.uv[0],t.uv[1]);
    let p = sheets[t.sheet.0].faces()[t.sheet.1].surface.point(t.uv[0]);
    assert!(cad_kernel::util::space::distance(p,[0.,0.,2.]) < ctx.tol);
}
