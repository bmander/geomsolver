//! **A point's burial over a sweep** (`swept::member::Swept::buried`, `deepest`): what holds it deepest inside
//! the tool over the roll, the instant and the tool's feature there, read exactly — the trim in the
//! sweep's own coordinates (docs/exact-sheets-plan.md).
use cad_kernel::query::Feature;
use cad_kernel::swept::member::{Solid,Swept};
use cad_kernel::trajectory::{Screw,Trajectory};

/// A unit-by-two-by-three box slid along x a unit a unit of the roll, over four: at `s` it covers
/// `x ∈ [s, s+1]`, so a point it passes is buried deepest where its middle passes, a half inside.
#[test]
fn a_box_slid_buries_a_point_deepest_where_its_middle_passes() {
    let tool = cad_kernel::build::block([0.;3],[1.,2.,3.]).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,4.]);
    let eps = 1e-6;
    // passed through: deepest at s = 2, half a unit inside, on a face square to the slide
    let b = swept.buried([2.5,1.,1.5],eps).unwrap().expect("a point the box passes is buried");
    assert!((b.at-2.).abs() < 1e-6 && (b.depth+0.5).abs() < 1e-9,"{b:?}");
    let Feature::Face {face,uv} = b.nearest.feature else { panic!("{b:?}") };
    let n = tool.faces()[face].surface.normal(uv).unwrap();
    assert!(n[0].abs() > 1.-1e-12,"{b:?}: {n:?}");
    // a point of the start pose's far face: the box holds it once it has moved on, a half deep at s = 0.5
    let b = swept.buried([1.,1.,1.5],eps).unwrap().expect("the start pose's far face is buried");
    assert!((b.at-0.5).abs() < 1e-6 && (b.depth+0.5).abs() < 1e-9,"{b:?}");
    // The side slides through this point over a unit of roll.
    for x in [[2.5,0.,1.5],[0.,1.,1.5],[5.,1.,1.5],[2.5,3.,1.],[5.5,1.,1.],[2.5,1.,3.5]] {
        assert_eq!(swept.buried(x,eps).unwrap(),None,"{x:?}");
    }
}

/// The same slide bounded over every interval (`Swept::deepest`): the burial where the box passes through,
/// and a point of its side, which the side slides along over a stretch of the roll — `φ` nought
/// all along it — read as standing on the tool, and a point
/// a hair inside the side as buried by the hair, by the side.
#[test]
fn a_box_slid_is_read_at_its_steps_along_its_side_too() {
    let tool = cad_kernel::build::block([0.;3],[1.,2.,3.]).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:std::f64::consts::TAU});
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,4.]);
    let b = swept.deepest([2.5,1.,1.5],256).unwrap().expect("a point the box passes is buried");
    assert!((b.at-2.).abs() < 1e-6 && (b.depth+0.5).abs() < 1e-9,"{b:?}");
    let side = swept.deepest([2.5,0.,1.5],256).unwrap();
    assert!(side.map_or(0.,|b| b.depth).abs() < 1e-9,"{side:?}");
    let b = swept.deepest([2.5,0.01,1.5],256).unwrap().expect("a hair inside the side");
    assert!((b.depth+0.01).abs() < 1e-9,"{b:?}");
    let Feature::Face {face,uv} = b.nearest.feature else { panic!("{b:?}") };
    let n = tool.faces()[face].surface.normal(uv).unwrap();
    assert!(n[1].abs() > 1.-1e-12,"{b:?}: {n:?}");
    for x in [[0.,1.,1.5],[5.5,1.,1.],[2.5,3.,1.],[2.5,1.,3.5]] {
        assert!(swept.deepest(x,256).unwrap().is_none_or(|b| b.depth > -1e-9),"{x:?}");
    }
}

/// **A point a hair past a concave run of a face's boundary, read warm, is not held by the face**
/// (#880 N8): a block with a round hole of radius one through it, slid up the hole's axis a
/// thousandth over the roll, and points in the hole a millionth from its wall, the top cap half a
/// millionth above them at the 26th of 64 steps. The cap's foot there is the nearest point of its
/// surface, but lies in the hole, past the cap's inner edge; the cap's loops drawn in its
/// parameters bulge into the hole by their chords' sag, far more than a millionth, so the read of
/// the feet carried from step to step (`Located::nearest_warm`) must measure the edges near the
/// point rather than trust the drawing's winding: read so, the cap held each point half a
/// millionth deep. They are outside at every step, a millionth from the wall.
#[test]
fn a_point_in_a_hole_a_hair_past_its_edge_is_not_held_by_the_cap_read_warm() {
    use cad_kernel::build::{prism,Profile,ProfileEdge};
    use cad_kernel::Frame;
    let (o,n) = ([0.;3],[0.,0.,1.]);
    let at = |x: f64,y: f64| [x,y,0.];
    let corners = [at(-2.,-2.),at(2.,-2.),at(2.,2.),at(-2.,2.)];
    let outer = (0..4).map(|k| ProfileEdge::Line {a:corners[k],b:corners[(k+1)%4]}).collect();
    // the hole's loop turned the other way round the profile's normal
    let hole = vec![ProfileEdge::Arc {frame:Frame::about(o,[0.,0.,-1.]),r:1.,span:None}];
    let tool = prism(&Profile {origin:o,normal:n,loops:vec![outer,hole],names:Vec::new()},0.,2.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:n,ratio:0.,advance:std::f64::consts::TAU*1e-3});
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    let swept = Swept::new(&solid,&path,[0.,1.]);
    for k in 0..24 {
        let a = std::f64::consts::TAU*(k as f64+0.37)/24.;
        let r = 1.-1e-6;
        let x = [r*a.cos(),r*a.sin(),2.+26./64.*1e-3-5e-7];
        let b = swept.deepest(x,64).unwrap().expect("the wall is within reach");
        assert!((b.depth-1e-6).abs() < 1e-9,"{x:?}: {b:?}");
    }
}

/// A complete circular cylinder is stationary as a set under its own
/// turn. The inverse point runs along the flank even over many turns.
#[test]
fn a_cylinder_sliding_on_itself_has_its_static_depth() {
    use cad_kernel::build::{prism,disc};
    let (o,z) = ([3.,-2.,1.],[0.,0.,1.]);
    let tool = prism(&disc(o,z,2.),0.,6.).unwrap();
    let path = Trajectory::Twist(Screw {origin:o,axis:z,ratio:1.,advance:0.});
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    let swept = Swept::new(&solid,&path,[80.*std::f64::consts::TAU,0.]);
    for (r,h) in [(1.,3.),(2.,3.),(2.-1e-6,3.),(2.+1e-6,3.),(1.,0.125),(2.3,6.4)] {
        let x = [o[0]+r,o[1],o[2]+h];
        let (u,v): (f64,f64) = (r-2.,(h-3_f64).abs()-3.);
        let exact = u.max(v).min(0.)+u.max(0.).hypot(v.max(0.));
        let b = swept.deepest(x,2).unwrap().unwrap();
        assert!((b.depth-exact).abs() < 1e-10,"{x:?}: {b:?}, expected {exact}");
        assert_eq!(b.at,0.);
        let held = swept.buried(x,1e-8).unwrap();
        assert_eq!(held.is_some(),exact < -1e-8);
    }
}

/// At roll t the two outer faces of the tumbling unit square are
/// equally close. Only an arc of width about 2δ reaches inside them.
/// The start, middle and end all have the same strictly positive
/// distance and the same rate. Reversing the roll gives the same dip.
#[test]
fn a_box_tumbling_about_an_edge_finds_a_dip_between_equal_readings() {
    use std::f64::consts::TAU;
    let tool = cad_kernel::build::block([0.;3],[1.,1.,1.]).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.});
    let solid = Solid::new(&tool,0.05,1.).unwrap();
    for roll in [[0.,2.*TAU],[2.*TAU,0.]] {
        let swept = Swept::new(&solid,&path,roll);
        for t in [0.1937_f64,1.703,5.13] {
            let (sn,cs) = t.sin_cos();
            let d = 1e-6;
            let x = [(1.-d)*(cs-sn),(1.-d)*(cs+sn),0.5];
            let b = swept.deepest(x,2).unwrap().unwrap();
            assert!((b.depth+d).abs() < 1e-9,"{t}: {b:?}");
            assert!(swept.buried(x,d*0.5).unwrap().is_some());
            assert!(swept.buried(x,d*2.).unwrap().is_none());
            assert!((b.at-t).abs().min((b.at-t-TAU).abs()) < 1e-9,"{t}: {b:?}");
        }
    }
}

/// Operation 3's budget counts time summed over faces, excluding the
/// construction of the sheets and the continuation and fitting of cuts.
#[test]
#[ignore = "timing gate, run on its own without other workloads"]
fn the_threads_burial_queries_take_under_ten_core_seconds() {
    let tool = crate::swept_folds::thread();
    let path = crate::swept_folds::in_mesh();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let named = cad_kernel::swept::strips::named(&tool,&path,[0.,0.3],0.01,tol).unwrap();
    eprintln!("{} cuts, {} naming walls, burial {:.3} core-seconds",named.cuts,named.walls,named.burial_seconds);
    assert!(named.walls > 0 && named.by_group[3] > 0);
    assert!(named.burial_seconds < 10.,"{named:?}");
}

/// The crest of the tapered thread is a cone. At axial station 11π
/// the middle of the crest straddles the ±π seam. An axial slide
/// decreases the radius available there, so the initial pose is deepest.
#[test]
fn a_helical_crest_has_the_same_depth_on_both_angle_lifts() {
    use std::f64::consts::{PI,TAU};
    let tool = crate::swept_folds::thread();
    let k = 2.;
    let solid = Solid::new(&tool,0.01,k).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:TAU});
    let swept = Swept::new(&solid,&path,[0.,0.01]);
    let (z,alpha,d) = (11.*PI,5_f64.to_radians(),1e-4);
    let r = 6.+z*alpha.tan()+2.5-d;
    for t in [-PI+1e-6,PI-1e-6] {
        let x = [z,30.+r*t.cos(),6.+r*t.sin()].map(|v| v/k);
        let depth = d*alpha.cos()/k;
        let b = swept.buried(x,depth*0.99).unwrap().unwrap();
        assert!((b.depth+depth).abs() < 1e-9,"{b:?}");
        assert!(swept.buried(x,depth*1.01).unwrap().is_none());
    }
}

/// **A point going from one part of the tool to another is read on the part it is nearest**: a coil of
/// three turns slid along its axis and a little across, each point passing between turn and turn. Its
/// least distance is no more than any read afresh along the way, the point a hair off or inside each
/// turn in its order. Read on from the foot it had, a point stayed on the turn it set out beside, and
/// was read 0.30 deep in a wire 0.2 through.
#[test]
fn a_point_passing_a_coils_turns_is_read_on_the_turn_it_is_nearest() {
    use cad_kernel::query::Located;
    let wire = cad_kernel::build::square([1.,0.,0.],[0.,1.,0.],0.1);
    let turns = 3.*std::f64::consts::TAU;
    let tool = cad_kernel::build::screwed(&wire,[0.;3],[0.,0.,1.],turns,1.8).unwrap();
    let solid = Solid::new(&tool,0.02,1.).unwrap();
    let located = Located::new(&tool,1e-9);
    for (lean,x) in [(0.03,[1.05,0.02,2.]),(-0.03,[0.93,0.05,2.]),(0.05,[0.1,1.05,2.]),(-0.04,[-1.,0.1,2.])] {
        let slide = [lean,0.,1.];
        let path = Trajectory::Twist(Screw {origin:[0.;3],axis:slide,ratio:0.,advance:std::f64::consts::TAU});
        let swept = Swept::new(&solid,&path,[0.,2.2]);
        let least = (0..=2000).filter_map(|i| {
            let m = path.pose(2.2*i as f64/2000.).unwrap();
            located.signed_near(m.inverse().point(x),f64::INFINITY)
        }).fold(f64::INFINITY,f64::min);
        let b = swept.deepest(x,32).unwrap();
        assert!(least < -1e-3,"{x:?}: a point the coil passes over, {least}");
        let b = b.unwrap_or_else(|| panic!("{x:?}: buried {least}, and read clear"));
        assert!(b.depth <= least+1e-9,"{x:?}: {least} deep and read {}",b.depth);
        assert!(b.depth >= least-1e-3,"{x:?}: {least} deep and read {}",b.depth);
    }
}
