//! **The front door** (#880 T6, `brep::swept::sweep`): the closed solid a tool fills under a motion
//! over a roll, no argument of it a blank, membership's bar the door's own. One case per road it
//! dispatches to, each held to a volume made apart from the build (a closed form, or the volume of
//! the bench's case that two kernels or a quadrature agree on, the sweep then cut from its body by
//! the ordinary Boolean); the door and the road it takes, called directly, giving the same solid;
//! and one refusal of each kind the door can be asked into, typed, with its witness.
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{disc,prism,sphere,torus};
use gcs_core::brep::props::volume;
use gcs_core::brep::swept::closed::Unbuilt;
use gcs_core::brep::swept::{door,sweep};
use gcs_core::brep::topo::Brep;
use gcs_core::brep::trajectory::{Screw,Trajectory};
use std::f64::consts::{PI,TAU};

type V = [f64;3];

/// The area of `b`'s boundary.
fn area(b: &Brep) -> f64 { b.faces.iter().map(|f| gcs_core::brep::props::area(b,f)).sum() }

/// A turn about the line through `o` along `axis`, a radian a radian of the roll.
fn turn(o: V,axis: V) -> Trajectory { Trajectory::Twist(Screw {origin:o,axis,ratio:1.,advance:0.}) }

/// A slide by `d` over the roll [0, τ] (a screw's advance is along a turn's roll).
fn slide(d: V) -> Trajectory {
    let l = gcs_core::space::norm(d);
    Trajectory::Twist(Screw {origin:[0.;3],axis:d.map(|x| x/l),ratio:0.,advance:l})
}

/// `path` read as a motion no constant twist takes: seen from a frame standing still.
fn as_any(path: Trajectory) -> Trajectory {
    let still = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:0.};
    Trajectory::Relative {source:Box::new(path),observer:Box::new(Trajectory::Twist(still))}
}

/// A solid built: valid at the tolerance, closed, and agreeing with membership through its box.
fn holds(built: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) {
    built.check(tol).unwrap_or_else(|e| panic!("the door's solid is no valid B-rep: {e}"));
    crate::swept_closed::agrees_over(built,tool,path,roll);
}

/// **The quotient's closed form: a convex polyhedral tool turned whole** (`turned_whole`): the block
/// (1, −½, 0)–(2, ½, 1) turned a whole turn about z sweeps the annulus between the radii its slices
/// reach, 1 and √4.25, a unit tall: `π (4.25 − 1)`.
#[test]
fn a_block_turned_whole_through_the_door_is_its_annulus() {
    let tool = crate::brep::block([1.,-0.5,0.],[2.,0.5,1.]);
    let path = turn([0.;3],[0.,0.,1.]);
    let tol = 1e-9;
    let built = sweep(&tool,&path,[0.,TAU],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let apart = PI*(4.25-1.);
    assert!((volume(&built)-apart).abs() <= 1e-9*apart,"{} against π (4.25 − 1) = {apart}",volume(&built));
    holds(&built,&tool,&path,[0.,TAU],tol);
}

/// **The quotient's shadow: a round tool turned whole** (`shadow::turned`, brep-bench
/// `v-wheel-turned-once-round-rod`'s wheel, which the arrangement refuses): its contacts laid in a
/// half-plane through the axis, kept by membership and revolved. Held to the volume of its shadow
/// worked apart from the build (the wheel's analytic margin, `swept_shadow`'s) to 1e-6; and the door
/// gives the solid the shadow gives called directly at the door's bar, to the bit.
#[test]
fn a_v_wheel_turned_whole_through_the_door_is_its_shadow() {
    let wheel = crate::swept_shadow::v_wheel();
    let path = turn([0.;3],[0.,0.,1.]);
    let tol = 1e-6;
    let built = sweep(&wheel,&path,[0.,TAU],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let road = gcs_core::brep::swept::shadow::turned(&wheel,[0.;3],[0.,0.,1.],door::bar(&wheel),tol).unwrap();
    assert_eq!(built.faces.len(),road.faces.len(),"the door's faces against the shadow's");
    assert_eq!((volume(&built),area(&built)),(volume(&road),area(&road)),"the door's solid is the shadow's");
    let (lo,hi) = wheel.bounds();
    let apart = crate::swept_shadow::turned_volume_apart(&crate::swept_shadow::v_wheel_margin,25.,[lo[2],hi[2]],32,1e-2);
    let v = volume(&built);
    assert!((v-apart).abs() <= 1e-6*apart,"the wheel turned whole: {v} against {apart} worked apart");
    holds(&built,&wheel,&path,[0.,TAU],tol);
}

/// **The arrangement: a block slid aslant** (the closed class's candidates in closed form): the
/// block (0, 0, 0)–(1, 2, 3) slid by (2, 1, ½) sweeps the Minkowski sum of the block and the
/// segment, `abc + |dₓ| bc + |d_y| ac + |d_z| ab` = 6 + 12 + 3 + 1.
#[test]
fn a_block_slid_aslant_through_the_door_is_its_zonotope() {
    let tool = crate::brep::block([0.;3],[1.,2.,3.]);
    let path = slide([2.,1.,0.5]);
    let tol = 1e-9;
    let built = sweep(&tool,&path,[0.,TAU],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let apart = 6.+2.*6.+1.*3.+0.5*2.;
    assert!((volume(&built)-apart).abs() <= 1e-9*apart,"{} against {apart}",volume(&built));
    holds(&built,&tool,&path,[0.,TAU],tol);
}

/// **The contact's road: a torus screwed, then cut from its rod by the Boolean** (brep-bench
/// `torus-screwed-through-rod`, `swept_contacts`'s case): the closed class refuses a torus leaning
/// to a screw (`Curved`), and the door takes it the contact's road. The rod less the door's sweep is
/// the volume of the helical heights the torus reaches at each radius, by quadrature apart from the
/// build, 1460.6300031715, at 1e-5. The door gives the solid the road gives called directly — the
/// contact's candidates trimmed by membership at the road's hair — to the same volume and faces.
#[test]
fn a_torus_screwed_through_the_door_then_cut_from_its_rod_is_its_groove() {
    use gcs_core::brep::swept::contacts::candidates;
    use gcs_core::brep::swept::trim::{trimmed,Trim};
    let h = (TAU*5.5/30.).atan();
    let tool = torus([11.5,0.,0.],[0.,h.cos(),-h.sin()],6.,2.).unwrap();
    let path = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:30.});
    let roll = [(-108f64).to_radians(),348f64.to_radians()];
    let tol = 1e-5;
    let built = sweep(&tool,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    let rod = prism(&disc([0.;3],[0.,0.,1.],5.),0.,20.).unwrap();
    let grooved = combined(&rod,&built,Op::Cut,tol).unwrap();
    let v = volume(&grooved);
    assert!((v-1460.6300031715).abs() <= 10.*tol,"the grooved rod's {v} against 1460.6300031715 apart from the build");
    let (cands,given) = candidates(&tool,&path,roll,tol).unwrap();
    let hair = (4.*tol).max(1e-6*tool.size());
    let (road,_) = trimmed(&tool,&path,roll,&cands,&given,door::bar(&tool),tol,Trim {resolution:tool.size()/32.,hair,reach:None})
        .unwrap_or_else(|u| panic!("the road called directly: {u:?}"));
    assert_eq!(built.faces.len(),road.faces.len(),"the door's faces against the road's");
    assert!((volume(&built)-volume(&road)).abs() <= 1e-9*volume(&road),"the door's {} against the road's {}",volume(&built),volume(&road));
}

/// **A motion keeping a plane: the rack's tooth** (`planar_solid`, brep-bench
/// `rack-cut-tooth-space`): the tooth's prism rolled on the pitch circle 60° either side of the pitch
/// point, seen from the blank, swept through the door and cut from the blank by the Boolean, to the
/// volume next.BREP and cadrs agree on to 8e-11, at a billionth.
#[test]
fn a_rack_tooth_through_the_door_then_cut_from_its_blank_is_its_tooth_space() {
    let (tip,root) = (0.842856,3.026666);
    use gcs_core::brep::build::Profile;
    let corners = [[18.,-2.,tip],[24.,-2.,root],[24.,-2.,-root],[18.,-2.,-tip]];
    let tooth = prism(&Profile {origin:corners[0],normal:[0.,1.,0.],loops:vec![crate::brep::poly(&corners)],names:Vec::new()},0.,10.).unwrap();
    let blank = prism(&disc([0.;3],[0.,1.,0.],22.),0.,6.).unwrap();
    let rack = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:0.,advance:-TAU*20.});
    let blank_turn = turn([0.;3],[0.,1.,0.]);
    let path = Trajectory::Relative {source:Box::new(rack),observer:Box::new(blank_turn)};
    let tol = gcs_core::brep::geom::tolerance(tooth.size());
    let swept = sweep(&tooth,&path,[-PI/3.,PI/3.],tol).unwrap_or_else(|u| panic!("{u:?}"));
    swept.check(tol).unwrap();
    let v = volume(&combined(&blank,&swept,Op::Cut,0.).unwrap());
    assert!((v/9042.502788955-1.).abs() <= 1e-9,"the tooth space's blank {v} against 9042.502788955");
}

/// **K2's sheet: a ball turned, read instant by instant** (`patches`): a ball of radius 1 about
/// (3, 0, 0) turned a radian about z, its motion seen from a frame standing still so no constant
/// twist is read, sweeps a radian of the torus of radii 3 and 1 and the ball's two halves at its
/// ends: `π r² R θ + 4/3 π r³` (Pappus), to a millionth.
#[test]
fn a_ball_under_any_motion_through_the_door_is_its_tube() {
    let tool = sphere([3.,0.,0.],[0.,0.,1.],1.).unwrap();
    let path = as_any(turn([0.;3],[0.,0.,1.]));
    let tol = 1e-6;
    let built = sweep(&tool,&path,[0.,1.],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let apart = PI*3.+4./3.*PI;
    assert!((volume(&built)-apart).abs() <= 1e-6*apart,"{} against π r² R θ + 4/3 π r³ = {apart}",volume(&built));
    built.check(tol).unwrap();
}

/// **The general road: a cube tumbling** (`general`, `swept_general`'s cube at 15°): a polyhedral
/// tool under a motion no constant twist takes, its candidates trimmed by membership. The door
/// gives the solid `closed` gives at the door's bar, called directly; its volume is held to a
/// Monte Carlo of the definition (the cube's corners carried back over the roll), within four sigma.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 38 s on the shared machine: the general road's trim and a Monte Carlo")]
fn a_cube_tumbling_through_the_door_is_the_general_roads() {
    let own = Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.25,advance:0.});
    let frame = turn([0.,0.5,0.5],[1.,0.,0.]);
    let path = Trajectory::Relative {source:Box::new(own),observer:Box::new(frame)};
    let cube = crate::brep::block([2.4,-0.6,1.4],[3.6,0.6,2.6]);
    let roll = [-15f64.to_radians(),15f64.to_radians()];
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let built = sweep(&cube,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let road = gcs_core::brep::swept::closed::closed(&cube,&path,roll,door::bar(&cube),tol).unwrap();
    assert_eq!(built.faces.len(),road.faces.len());
    assert!((volume(&built)-volume(&road)).abs() <= 1e-12*volume(&road));
    // the definition: a point in the cube carried back by some pose of 2000
    let back: Vec<_> = (0..=2000).map(|i| path.pose(roll[0]+(roll[1]-roll[0])*i as f64/2000.).unwrap().inverse()).collect();
    let inside = |p: V| back.iter().any(|m| { let q = m.point(p); (0..3).all(|k| q[k] >= [2.4,-0.6,1.4][k] && q[k] <= [3.6,0.6,2.6][k]) });
    let (lo,hi) = built.bounds();
    let (mc,sigma) = crate::swept_closed::monte_carlo(lo,hi,20_000,5,&inside);
    let v = volume(&built);
    assert!((mc-v).abs() <= 4.*sigma,"a Monte Carlo of the definition {mc} ± {sigma} against the door's {v}");
    holds(&built,&cube,&path,roll,tol);
}

/// **The door's bar is the tool's**: a thousandth of the least radius its round faces and circles
/// hold, or of its size where it holds none.
#[test]
fn the_doors_bar_is_a_thousandth_of_the_least_radius_the_tool_holds() {
    let drum = prism(&disc([3.,0.,0.],[0.,0.,1.],0.5),0.,2.).unwrap();
    assert!((door::bar(&drum)-0.5e-3).abs() <= 1e-15,"{}",door::bar(&drum));
    let ring = torus([0.;3],[0.,0.,1.],6.,2.).unwrap();
    assert!((door::bar(&ring)-2e-3).abs() <= 1e-15,"{}",door::bar(&ring));
    let block = crate::brep::block([0.;3],[1.,2.,2.]);
    assert!((door::bar(&block)-3e-3).abs() <= 1e-15,"{}",door::bar(&block));
}

/// **What the door refuses, typed, with its witness**, none naming a blank (each kind the door
/// can be asked into apart, so each is timed alone): a drum halved along its axis — a cylinder's
/// face beside a plane, no polyhedron, no solid of revolution, no ring — turned about a line square
/// to its axis and read as any motion, which no road reads, `Curved` at a point of the tool.
#[test]
fn a_tool_no_road_reads_is_refused_through_the_door_as_curved() {
    let drum = prism(&disc([2.,0.,0.],[1.,0.,0.],1.),0.,2.).unwrap();
    let half = combined(&drum,&crate::brep::block([1.,-2.,0.],[5.,2.,2.]),Op::Common,1e-9).unwrap();
    let curved = sweep(&half,&as_any(turn([0.;3],[0.,0.,1.])),[0.,1.],1e-6);
    let Err(Unbuilt::Curved {at}) = curved else { panic!("{curved:?}") };
    let (lo,hi) = half.bounds();
    assert!((0..3).all(|k| at[k] >= lo[k]-1e-6 && at[k] <= hi[k]+1e-6),"{at:?}, a point of the tool");
}

/// A ball turned beside the axis nearer it than its radius, read as any motion, `Folded` at a point
/// of its contact; a ball screwed a turn and a half at a lead short of its diameter, `Returns`
/// between its centre's passes.
#[test]
fn a_sheet_folding_or_coming_back_is_refused_through_the_door_by_name() {
    let ball = |c: V,r: f64| sphere(c,[0.,0.,1.],r).unwrap();
    let folded = sweep(&ball([0.4,0.,0.],0.5),&as_any(turn([0.;3],[0.,0.,1.])),[0.,1.],1e-6);
    let Err(Unbuilt::Folded {at}) = folded else { panic!("{folded:?}") };
    assert!(at.iter().all(|x| x.is_finite()),"{at:?}");
    let screw = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.6});
    let back = sweep(&ball([2.,0.,0.],0.5),&as_any(screw),[0.,1.5*TAU],1e-6);
    let Err(Unbuilt::Returns {at}) = back else { panic!("{back:?}") };
    assert!((at[0].hypot(at[1])-2.).abs() <= 0.1,"between the centre's passes: {at:?}");
}

/// A tool with no face, and a roll not finite, `Failed`, before anything is read.
#[test]
fn a_tool_with_no_face_or_a_roll_not_finite_is_refused_by_the_door() {
    let empty = Brep {vertices:Vec::new(),edges:Vec::new(),faces:Vec::new(),given:Vec::new()};
    assert!(matches!(sweep(&empty,&turn([0.;3],[0.,0.,1.]),[0.,1.],1e-6),Err(Unbuilt::Failed(_))));
    let ball = sphere([0.;3],[0.,0.,1.],1.).unwrap();
    assert!(matches!(sweep(&ball,&slide([1.,0.,0.]),[0.,f64::NAN],1e-6),Err(Unbuilt::Failed(_))));
}

/// brep-bench's bull-nose mill (radius 2 from 1.5 below the origin to 5 above it, its bottom corner
/// rounded to 0.5, upright about the origin), the path of pieces it is carried along — a line along
/// x to (20, 0), a quarter turn of radius 10 about the vertical line through (20, 10), a line along
/// y to (30, 30), each at unit speed — the roll's end, and the swept volume made apart:
/// `∫ (2 ρ L + π ρ²) dz` = 1523.4743949857755 (the mill's radius `ρ(z)` over its height, `L` =
/// 40 + 5π the axis's path: the arc's radius 10 past the mill's 2, nothing overlaps).
fn bull_nose_along_line_arc_line() -> (Brep,Trajectory,f64,f64) {
    use gcs_core::brep::build::{Profile,ProfileEdge,revolve};
    use gcs_core::brep::geom::Frame;
    use gcs_core::brep::trajectory::{Piece,Pose};
    use std::f64::consts::FRAC_PI_2;
    let at = |x: f64,z: f64| [x,0.,z];
    let z0 = -1.5;
    let corner = Frame::new(at(1.5,z0+0.5),[0.,-1.,0.],[1.,0.,0.]);
    let edges = vec![ProfileEdge::Line {a:at(0.,z0),b:at(1.5,z0)},ProfileEdge::Arc {frame:corner,r:0.5,span:Some([-FRAC_PI_2,0.])},
        ProfileEdge::Line {a:at(2.,z0+0.5),b:at(2.,5.)},ProfileEdge::Line {a:at(2.,5.),b:at(0.,5.)},ProfileEdge::Line {a:at(0.,5.),b:at(0.,z0)}];
    let mill = revolve(&Profile {origin:[0.,0.,z0],normal:[0.,1.,0.],loops:vec![edges],names:Vec::new()},[0.,0.,z0],[0.,0.,1.],TAU).unwrap();
    let taken_up = |twist: Screw,left: Pose,start: f64| Trajectory::Placed {twist,at:left.then(twist.pose(-start))};
    let along_x = Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:0.,advance:TAU};
    let bend = Screw {origin:[20.,10.,0.],axis:[0.,0.,1.],ratio:0.1,advance:0.};
    let along_y = Screw {origin:[0.;3],axis:[0.,1.,0.],ratio:0.,advance:TAU};
    let bends = [20.,20.+FRAC_PI_2*10.];
    let end = bends[1]+20.;
    let second = taken_up(bend,along_x.pose(bends[0]),bends[0]);
    let third = taken_up(along_y,second.pose(bends[1]).unwrap(),bends[1]);
    let path = Trajectory::pieces(vec![Piece {over:[0.,bends[0]],path:Trajectory::Twist(along_x)},Piece {over:bends,path:second},
        Piece {over:[bends[1],end],path:third}],1e-7,80.).unwrap();
    let apart = {
        let l = 40.+5.*PI;
        let (rho,rho2) = (12.+0.75+PI/16.,24.+1.125+3.*PI/16.+0.125*2./3.);
        2.*rho*l+PI*rho2
    };
    (mill,path,end,apart)
}

/// **A bull nose along a line, an arc and a line** (brep-bench `bull-nose-along-line-arc-line`): the
/// door, asking `closed`'s one arrangement of every piece's candidates, builds the sweep to the
/// volume made apart. It returned a solid 0.70 larger, its judge passing it, while the meeting of a
/// slide's corner cylinder and the turn's torus round their shared meridian at each join was read
/// as that meridian alone (`ssi::tube_along_torus`, the crossing beside it left out; the solid
/// kept whole is `the_judge_refuses_the_bull_nose_built_wrong`'s).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 16 s: three pieces' candidates on one arrangement")]
fn a_bull_nose_along_a_line_an_arc_and_a_line_through_the_door_is_its_sweep() {
    let (mill,path,end,apart) = bull_nose_along_line_arc_line();
    match sweep(&mill,&path,[0.,end],1e-7) {
        Ok(built) => assert!((volume(&built)-apart).abs() <= 1e-9*apart,"{} against {apart}",volume(&built)),
        Err(why) => panic!("{why:?}"),
    }
}

/// **The judge refuses the bull nose built wrong** (#880 K1, the epic's first rule): the solid the
/// arrangement built along the line, the arc and the line before the crossing of a corner's cylinder
/// and a turn's torus was met (`swept_door/bull-nose-built-wrong.json`, this kernel's own B-rep
/// written whole: 1524.1757 where the sweep is 1523.4744, valid and closed), judged again apart from
/// its build with no witness of its cells — refused `Wrong` at a point a hair inside a face of it
/// that membership holds outside the sweep: the plane of the first slide's inner side carried down
/// past its corner's round, from the turn's ring torus to the join. Its grid over the domain alone
/// passed it: the 0.70 too much is one part in 64 000 of the box.
#[test]
fn the_judge_refuses_the_bull_nose_built_wrong() {
    use gcs_core::brep::swept::closed::judge;
    use gcs_core::brep::swept::{dump,member};
    let (mill,path,end,apart) = bull_nose_along_line_arc_line();
    let text = include_str!("swept_door/bull-nose-built-wrong.json");
    let wrong = dump::read(text).unwrap();
    let tol = 1e-7;
    wrong.check(tol).unwrap();
    assert!((volume(&wrong)-1524.1757357816714).abs() <= 1e-9*apart && volume(&wrong)-apart > 0.7,"{}",volume(&wrong));
    let (lo,hi) = wrong.bounds();
    let domain = gcs_core::brep::build::block(lo.map(|x| x-2.),hi.map(|x| x+2.)).unwrap();
    let solid = member::Solid::new(&mill,door::bar(&mill),1.).unwrap();
    let swept = member::Swept::new(&solid,&path,[0.,end]);
    match judge(&wrong,&swept,&domain,None,&[],tol) {
        Err(Unbuilt::Wrong {at,held:true}) => {
            // (a point the solid holds and the sweep, read finely over the roll, leaves out)
            assert!(swept.member(at) == Ok(false),"{at:?}");
        }
        other => panic!("the wrong solid judged {other:?}"),
    }
}

/// **A bull nose turned a quarter about a vertical line 10 off its axis, from a pose turned 2 rad**
/// (the bend of `bull_nose_along_line_arc_line` alone, as its path places it): the turn's sweep,
/// `(π/2) · 10 · A` over the mill's whole meridian section `A` and the mill's own volume. Its end
/// pose's torus touches the torus its meridian turns into round that meridian: read with the gap
/// the centres' last bits gave, four ulps off the touch, the crossing beside it closed into a loop
/// short of the tube's bottom (`ssi::tori_touching`), and the cell inside the turned torus ran on
/// round the whole turn — refused `Wrong` by the judge, as built from some starting angles and not
/// others.
#[test]
fn a_bull_nose_turned_from_a_pose_turned_two_radians_is_its_sweep() {
    let (mill,path,_,_) = bull_nose_along_line_arc_line();
    let Trajectory::Pieces(pieces) = &path else { unreachable!() };
    let bend = &pieces.pieces()[1];
    let section = 2.*(2.*6.5-(0.25-PI/16.));
    let own = TAU*(12.+0.5625+(0.25*PI/4.)*(1.5+2./(3.*PI)));
    let apart = 0.5*PI*10.*section+own;
    let built = sweep(&mill,&bend.path,bend.over,1e-7).unwrap_or_else(|why| panic!("{why:?}"));
    assert!((volume(&built)-apart).abs() <= 1e-9*apart,"{} against {apart}",volume(&built));
}

/// **A thread with a run-out through the door** (brep-bench `swept/square-thread-with-a-run-out`,
/// #880 K1: a screw among a path's pieces): #886's bar `4 ≤ x ≤ 12, |y| ≤ 8, |z| ≤ 1` screwed about
/// z rising 6 a turn from −90° to 900°, then slid 3 along −x straight back along its length, taken
/// up where the screw left it — one path, one sweep: each piece's by its own road, united. Apart
/// from the build: the screw's sweep in closed form (`swept_closed::screwed_bar_volume`, over 990°),
/// the slide's the bar drawn out 3 more along its length (its outer `3 × 16 × 2` new, the rest the
/// bar at the screw's end pose), less what of that new part the screw's sweep already holds. A
/// point of it, `ρ` from the axis and `φ` round from −x, at height `z`, is held where the bar's
/// poses a turn `δ ≥ 0` back from the end, lowered `kδ`, reach it: its arc at `ρ` is
/// `acos(12/ρ) ≤ |α| ≤ asin(8/ρ)`, entered from `φ` (inside the end pose's `|α| < acos(12/ρ)`) at
/// `δ = acos(12/ρ) − φ`, by when the bar has sunk `kδ`; so of `z ∈ [14, 16]` the screw holds the
/// `2 − k (acos(12/ρ) − φ)` below, out to `ρ = √208`. Integrated over the new part's section by
/// adaptive Simpson (to 1e-12). Cut from the rod of radius 5 and length 20, held to the bench's
/// settled measures (three kernels to 4e-11).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, about 40 s: the screw's arrangement, the union, the cut")]
fn a_square_thread_with_a_run_out_through_the_door_is_its_sweep() {
    use gcs_core::brep::trajectory::{Piece,Pose};
    let bar = gcs_core::brep::build::block([4.,-8.,-1.],[12.,8.,1.]).unwrap();
    let screw = Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:6.};
    let screwed = [-90f64.to_radians(),900f64.to_radians()];
    let join = screwed[1];
    let slide = Screw {origin:[0.;3],axis:[-1.,0.,0.],ratio:0.,advance:3.};
    let back = Pose {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],p:[3.*join/TAU,0.,0.]};
    let path = Trajectory::pieces(vec![Piece {over:screwed,path:Trajectory::Twist(screw)},
        Piece {over:[join,join+TAU],path:Trajectory::Placed {twist:slide,at:screw.pose(join).then(back)}}],1e-7,30.).unwrap();
    let tol = gcs_core::brep::geom::tolerance(30.);
    let built = sweep(&bar,&path,[screwed[0],join+TAU],tol).unwrap_or_else(|why| panic!("{why:?}"));
    built.check(tol).unwrap();
    // what of the new part the screw holds, over its section `−15 ≤ x ≤ −12, |y| ≤ 8`
    let k = 6./TAU;
    let held = |x: f64,y: f64| {
        let rho = x.hypot(y);
        if rho >= 208f64.sqrt() { return 0. }
        let phi = (-y).atan2(-x);
        (2.-k*((12./rho).acos()-phi)).clamp(0.,2.)
    };
    fn simpson(f: &dyn Fn(f64) -> f64,a: f64,b: f64,eps: f64) -> f64 {
        fn step(f: &dyn Fn(f64) -> f64,a: f64,b: f64,fa: f64,fm: f64,fb: f64,whole: f64,eps: f64,depth: u32) -> f64 {
            let m = 0.5*(a+b);
            let (lm,rm) = (f(0.5*(a+m)),f(0.5*(m+b)));
            let (left,right) = ((m-a)/6.*(fa+4.*lm+fm),(b-m)/6.*(fm+4.*rm+fb));
            if depth == 0 || (left+right-whole).abs() <= 15.*eps { return left+right+(left+right-whole)/15. }
            step(f,a,m,fa,lm,fm,left,0.5*eps,depth-1)+step(f,m,b,fm,rm,fb,right,0.5*eps,depth-1)
        }
        let (fa,fm,fb) = (f(a),f(0.5*(a+b)),f(b));
        step(f,a,b,fa,fm,fb,(b-a)/6.*(fa+4.*fm+fb),eps,40)
    }
    let overlap = simpson(&|x| simpson(&|y| held(x,y),-8.,8.,1e-13),-15.,-12.,1e-12);
    let apart = crate::swept_closed::screwed_bar_volume(screwed[1]-screwed[0])+3.*16.*2.-overlap;
    assert!((volume(&built)-apart).abs() <= 1e-8*apart,"{} against {apart} (the screw's held {overlap})",volume(&built));
    let rod = prism(&disc([0.;3],[0.,0.,1.],5.),0.,20.).unwrap();
    let cut = combined(&rod,&built,Op::Cut,tol).unwrap();
    let (v,a) = (volume(&cut),area(&cut));
    assert!((v-1364.02421385).abs() <= 1e-6*1364.02421385 && (a-822.6335769893).abs() <= 1e-6*822.6335769893,"{v} {a}");
}
