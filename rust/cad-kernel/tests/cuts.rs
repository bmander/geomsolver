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

/// A missing motion bound cannot silently remove a cut from the lattice.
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
