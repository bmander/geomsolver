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
    // the sweep's start and its end, and points beside it: nothing holds them (a point of its side,
    // on the box over a stretch of the roll as the face slides along itself, is not read here: a
    // first-order bound never clears a stretch where the distance stays nought)
    for x in [[0.,1.,1.5],[5.,1.,1.5],[2.5,3.,1.],[5.5,1.,1.],[2.5,1.,3.5]] {
        assert_eq!(swept.buried(x,eps).unwrap(),None,"{x:?}");
    }
}

/// The same slide read at its steps (`Swept::deepest`): the burial where the box passes through,
/// and a point of its side, which the side slides along over a stretch of the roll — `φ` nought
/// all along it, where `buried`'s bound never clears — read as standing on the tool, and a point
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
