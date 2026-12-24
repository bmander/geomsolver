//! **The contact's road under any motion** (`brep::swept::general`, #880 T1d): a tool carried by a
//! motion no constant twist takes, its candidates edges whose numbers move with the roll — each
//! sharp edge's fan, each plane face's characteristic line — and the tool at either end, trimmed by
//! membership and judged. The contact itself is read exactly: its shape changes only where the
//! instants say, and each piece's ends stand where the faces' `n · v` say.
use cad_kernel::trajectory::{Screw,Trajectory};

/// brep-bench's `swept/tumbling-cube`'s motion: turned by `t/4` about the vertical line through
/// `(2, 0, 0)`, seen from a frame turning by `t` about the line through `(0, 0.5, 0.5)` along `x`.
fn tumble() -> Trajectory {
    let own = Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.25,advance:0.});
    let frame = Trajectory::Twist(Screw {origin:[0.,0.5,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.});
    Trajectory::Relative {source:Box::new(own),observer:Box::new(frame)}
}

/// The cube of edge 1.2 about `(3, 0, 2)`.
fn cube() -> cad_kernel::topo::Brep { crate::brep::block([2.4,-0.6,1.4],[3.6,0.6,2.6]) }

/// **A cube tumbling fifteen degrees either way is built by the general road** (#942 T1d-cube): one
/// of its fans passes back through itself and is cut into two runs, their crossing given, which
/// ends at the pinch where it is born on the rim the runs share; that crossing is built from the
/// pinch (`general::handle`) and the walls' feet read by a bounded Levenberg–Marquardt from the
/// nearest few of a grid, where a foot once fell on a run's other fold. Held
/// to membership through its box (a membership count of 40000 points gives 3.463 ± 0.018 against
/// its 3.4739).
#[test]
fn a_cube_tumbling_fifteen_degrees_is_built_by_the_general_road() {
    let cube = cube();
    let roll = [-15f64.to_radians(),15f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(cube.size());
    let path = tumble();
    let built = cad_kernel::sweeps::sweep(&cube,&path,roll,tol).unwrap().built().unwrap();
    built.check(tol).unwrap();
    let v = cad_kernel::props::volume(&built);
    // (to a ten-millionth: where each foot settles beside the pinch moves it by that much)
    assert!((v-3.473927661217455).abs() <= 1e-7*v,"{v}");
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// **A cube tumbling two degrees either way is built by the general road through `closed`** (#880
/// T1d): no convex solid of revolution, so K2 refused it (`Curved` at its corner) before reading
/// anything; `closed` now asks the general road, its candidates trimmed by membership and judged, and
/// the solid is held to membership at points through its box.
#[test]
fn a_cube_tumbling_two_degrees_is_built_by_the_general_road() {
    let cube = cube();
    let roll = [-2f64.to_radians(),2f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(cube.size());
    let path = tumble();
    let built = cad_kernel::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// **A cube tumbling five degrees either way is built** (#880 T1d): its top front edge's fan and its
/// top side edge's, sharing the path of the corner between them, cross a second time beside that
/// path, which the road traces (`general::beside_rails`) — given the path alone, the arrangement
/// sought nothing more of the pair and left a hole between the two fans.
#[test]
fn a_cube_tumbling_five_degrees_is_built_by_the_general_road() {
    let cube = cube();
    let roll = [-5f64.to_radians(),5f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(cube.size());
    let path = tumble();
    let built = cad_kernel::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// Exercise the trim directly so a second traversal cannot mask a
/// failure. At 30° two incoming halves chose the same tangent exit.
/// At rate 0.2 a redundant sliver used a rim alone and a cut a third time.
/// At rate -0.25 the retained uses of a rim had the same direction.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: three general sweep arrangements")]
fn trim_closure_resolves_a_tangent_an_excess_sheet_and_an_orientation() {
    let tool = cube();
    let tol = cad_kernel::geom::tolerance(tool.size());
    for (angle,rate,expected) in [(30_f64,0.25,5.26545181),(75.,0.2,10.74533770),(75.,-0.25,9.18434445)] {
        let roll = [-angle.to_radians(),angle.to_radians()];
        let mut path = tumble();
        let Trajectory::Relative {source,..} = &mut path else { unreachable!() };
        let Trajectory::Twist(s) = source.as_mut() else { unreachable!() };
        s.ratio = rate;
        let (walls,given) = cad_kernel::swept::general::candidates(&tool,&path,roll,tol).unwrap();
        let trim = cad_kernel::swept::trim::Trim {
            resolution:tool.size()/32.,hair:(4.*tol).max(1e-6*tool.size()),reach:None,plug:false,by_burial:false,
        };
        let (body,report) = cad_kernel::swept::trim::trimmed(&tool,&path,roll,&walls,&given,tool.size(),tol,trim).unwrap();
        body.check(tol).unwrap();
        assert!(report.pieces[0] <= report.pieces[1]);
        let v = cad_kernel::props::volume(&body);
        assert!((v-expected).abs() < 1e-6*expected,"angle {angle}, rate {rate}, volume {v}");
        crate::swept_closed::agrees_over(&body,&tool,&path,roll);
    }
}

/// A spur can masquerade as a second exit. Forcing the unpruned
/// junction here left four uses of one rail. The ordinary walk on
/// the pruned graph already closes, with no need to force a turn.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: tilted sweep with a spur")]
fn trim_closure_prunes_spurs_before_forcing_a_tangent() {
    let tool = cube();
    let mut path = tumble();
    let Trajectory::Relative {observer,..} = &mut path else { unreachable!() };
    let Trajectory::Twist(t) = observer.as_mut() else { unreachable!() };
    let (sn,cs) = (-5_f64).to_radians().sin_cos();
    t.axis = [cs,0.,sn];
    let roll = [-75_f64.to_radians(),75_f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    let body = cad_kernel::swept::closed::closed(&tool,&path,roll,tool.size(),tol).unwrap();
    body.check(tol).unwrap();
    let v = cad_kernel::props::volume(&body);
    assert!((v-12.15999005).abs() < 1e-6*v,"{v}");
    crate::swept_closed::agrees_over(&body,&tool,&path,roll);
}

/// Reversing both twists swaps and negates the endpoints. A symmetric
/// interval would not catch using the original endpoints by mistake.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: retry an asymmetric general sweep")]
fn trim_closure_keeps_the_original_asymmetric_interval() {
    let tool = cube();
    let path = tumble();
    let roll = [-90_f64.to_radians(),60_f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    let body = cad_kernel::sweeps::sweep(&tool,&path,roll,tol).unwrap().built().unwrap();
    body.check(tol).unwrap();
    let v = cad_kernel::props::volume(&body);
    assert!((v-11.33276445).abs() < 1e-6*v,"{v}");
    crate::swept_closed::agrees_over(&body,&tool,&path,roll);
}

#[test]
fn the_foot_of_a_nearly_tangential_ruling_uses_the_transverse_velocity() {
    use cad_kernel::family::{Run,Sheet,Stations,NODES};
    use cad_kernel::geom::{DefinedSurface,Frame,Surface};
    use std::sync::Arc;
    // X(u,t) = (u+t, 1e-7 t, 0). The two rates are nearly parallel,
    // yet there is a unique preimage, even from the opposite end.
    let at = NODES.map(|t| 0.5+0.5*t);
    let stations = Arc::new(Stations::new(vec![[0.,1.]],vec![at]).unwrap());
    let nodes = at.iter().map(|&t| vec![t,1e-7*t,0.,t+1.,1e-7*t,0.]).collect();
    let sheet = Sheet::new(Run::Line,stations,nodes,false).unwrap();
    let wall = Surface::Defined(Frame::WORLD,DefinedSurface::new(sheet));
    for t in [0.1,0.4,0.9] {
        let p = wall.point([1.-t,t]);
        let uv = wall.inverse_near(p,[t,1.-t]);
        assert!(cad_kernel::util::space::distance(wall.point(uv),p) < 1e-10,"{t} {uv:?}");
    }
}

/// The hard cases from the side, tilt and combined-parameter search.
/// Keep the profile's local origin and extrusion used by the search.
fn check_tumbling_prism(side: f64, [y,z]: [f64;2], rate: f64, tilt: f64, degrees: [f64;2], expected: f64) {
    use cad_kernel::build::{prism,Profile};
    let center = [3.,0.,2.];
    let (a,b) = (center.map(|x| x-side/2.),center.map(|x| x+side/2.));
    let corners = [a,[b[0],a[1],a[2]],[b[0],b[1],a[2]],[a[0],b[1],a[2]]];
    let profile = Profile {origin:a,normal:[0.,0.,1.],loops:vec![crate::brep::poly(&corners)],names:vec![]};
    let tool = prism(&profile,0.,b[2]-a[2]).unwrap();
    let (sn,cs) = tilt.to_radians().sin_cos();
    let path = Trajectory::Relative {
        source:Box::new(Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:rate,advance:0.})),
        observer:Box::new(Trajectory::Twist(Screw {origin:[0.,y,z],axis:[cs,0.,sn],ratio:1.,advance:0.})),
    };
    let roll = degrees.map(f64::to_radians);
    let size = tool.size();
    let tol = cad_kernel::geom::tolerance(size);
    let body = cad_kernel::sweeps::closed(&tool,&path,roll,size,tol).unwrap();
    body.check(tol).unwrap();
    let volume = cad_kernel::props::volume(&body);
    assert!((volume-expected).abs() < 1e-6*expected,"tilt {tilt}, volume {volume}");
    let text = cad_kernel::step::write(&body,"tumbling prism",cad_kernel::geom::tolerance(body.size()),cad_kernel::step::Fit::Exact).unwrap();
    cad_kernel::step_check::verify(&text,&cad_kernel::step_check::Solid::of(&body)).unwrap();
    crate::swept_closed::agrees_over(&body,&tool,&path,roll);
}

#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: contact branches and end planes")]
fn tumbling_prism_reaches_the_rim_and_shared_vertex() {
    check_tumbling_prism(0.6,[0.5,0.5],0.25,0.,[-75.,75.],2.54119799);
    check_tumbling_prism(1.1,[0.58,0.44],0.2,2.,[-65.,85.],8.87809167);
    check_tumbling_prism(1.4,[0.3,0.7],0.35,-8.,[-45.,100.],16.24491747);
}

#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: fixed endpoints and folds")]
fn tumbling_prism_closes_at_fixed_endpoints_and_folds() {
    check_tumbling_prism(1.55,[0.4,0.4],0.5,12.,[-30.,60.],11.41867189);
    check_tumbling_prism(1.2,[0.5,0.5],0.25,15.,[-75.,75.],7.73009865);
    check_tumbling_prism(1.2,[0.5,0.5],0.25,30.,[-75.,75.],5.081207);
}

/// Invoke the forward trim directly. One trace followed the common
/// vertex path through a stationary contact. Another stopped inside
/// both sheets, short of a junction with a third fan, and is completed
/// by the trim still. The first now ends at the contact, both branches
/// leaving it given (#1179), and needs no completing: so it is trimmed
/// as it is given, and again from the trace as it was, one curve along
/// the path to the contact and out along the one branch, which the trim
/// must complete to the same solid.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: continue two ruled intersections")]
fn ruled_branch_reaches_the_contact_and_the_triple_point() {
    use cad_kernel::geom::{Curve,curve_domain};
    use cad_kernel::util::space::distance;
    for (half,end,expected) in [(0.6,0_f64,6.69246644),(0.4,75.,4.65109090)] {
        let center = [3.,0.,2.];
        let tool = crate::brep::block(center.map(|x| x-half),center.map(|x| x+half));
        let path = tumble();
        let roll = [-75_f64.to_radians(),end.to_radians()];
        let size = tool.size();
        let tol = cad_kernel::geom::tolerance(size);
        let (walls,mut given) = cad_kernel::swept::general::candidates(&tool,&path,roll,tol).unwrap();
        let built = |given: &[cad_kernel::topo::Given]| -> usize {
            let trim = cad_kernel::swept::trim::Trim {
                resolution:size/32.,hair:(4.*tol).max(1e-6*size),reach:None,plug:false,by_burial:false,
            };
            let (body,report) = cad_kernel::swept::trim::trimmed(&tool,&path,roll,&walls,given,size,tol,trim).unwrap();
            body.check(tol).unwrap();
            let v = cad_kernel::props::volume(&body);
            assert!((v-expected).abs() < 1e-6*expected,"half {half}, end {end}, volume {v}");
            crate::swept_closed::agrees_over(&body,&tool,&path,roll);
            report.completed
        };
        let completed = built(&given);
        if end > 0. {
            assert!(completed > 0,"the branch short of the triple point completed");
            continue
        }
        // two branches of one meeting leaving one point of the path the two walls share
        let ends = |c: &Curve| curve_domain(c).map(|[a,b]| [c.point(a),c.point(b)]).unwrap();
        let at = given.iter().position(|g| matches!(g.curves.as_slice(),[_,x,y] if distance(ends(x)[0],ends(y)[0]) < tol))
            .expect("both branches leaving the contact given");
        let [rail,_,out] = given[at].curves.as_slice() else { unreachable!() };
        let contact = ends(out)[0];
        let foot = rail.inverse(contact);
        assert!(distance(rail.point(foot),contact) < 4.*tol,"the contact on the walls' common path");
        // the trace as it was: from the path's start along it to the contact, and out along the branch
        let ([r0,_],[o0,o1]) = (curve_domain(rail).unwrap(),curve_domain(out).unwrap());
        let along = |c: &Curve,a: f64,b: f64,n: usize| (0..=n).map(|k| c.point(a+(b-a)*k as f64/n as f64)).collect::<Vec<_>>();
        let mut points = along(rail,r0,foot,240);
        points.extend(along(out,o0,o1,60).into_iter().skip(1));
        let mut params = vec![0.];
        for w in points.windows(2) { params.push(params[params.len()-1]+distance(w[0],w[1])) }
        let trace = Curve::BSpline(std::sync::Arc::new(cad_kernel::nurbs::interpolate(&points,&params,3).unwrap()));
        let rail = rail.clone();
        given[at].curves = vec![rail,trace];
        assert!(built(&given) > 0,"the trace along the path completed");
    }
}

/// A singularity of the supporting sheet need not survive trimming.
/// Splitting every such fan up front left a rail with only one use
/// in both directions for a rate change and a small axis tilt.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: preserve two existing trims")]
fn ruled_branch_preserves_closed_trims_near_a_pinch() {
    let tool = cube();
    let roll = [-75_f64.to_radians(),75_f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    for (rate,tilt,expected) in [(0.249,0_f64,11.09229641),(0.25,0.1,11.07758902)] {
        let (s,c) = tilt.to_radians().sin_cos();
        let path = Trajectory::Relative {
            source:Box::new(Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:rate,advance:0.})),
            observer:Box::new(Trajectory::Twist(Screw {origin:[0.,0.5,0.5],axis:[c,0.,s],ratio:1.,advance:0.})),
        };
        let body = cad_kernel::swept::closed::closed(&tool,&path,roll,tool.size(),tol).unwrap();
        body.check(tol).unwrap();
        let v = cad_kernel::props::volume(&body);
        assert!((v-expected).abs() < 1e-6*expected,"rate {rate}, tilt {tilt}, volume {v}");
        crate::swept_closed::agrees_over(&body,&tool,&path,roll);
    }
}

/// At zero roll the normal velocity vanishes along an entire
/// horizontal edge. The moving chord and the fan share its rim.
/// The very short strip on the positive side used to leave a rail
/// open. The three volumes must also vary continuously across it.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: straddle a whole-edge contact")]
fn whole_edge_contact_and_both_neighbours_close() {
    let tool = crate::brep::block([2.5,-0.5,1.5],[3.5,0.5,2.5]);
    let roll = [-5_f64.to_radians(),5_f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    for (y,expected) in [(0.4999,1.403216267),(0.5,1.403233595),(0.5001,1.403250924)] {
        let path = Trajectory::Relative {
            source:Box::new(Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.25,advance:0.})),
            observer:Box::new(Trajectory::Twist(Screw {origin:[0.,y,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.})),
        };
        let body = cad_kernel::swept::closed::closed(&tool,&path,roll,tool.size(),tol).unwrap();
        body.check(tol).unwrap();
        let v = cad_kernel::props::volume(&body);
        assert!((v-expected).abs() < 1e-7*expected,"observer y {y}, volume {v}");
        crate::swept_closed::agrees_over(&body,&tool,&path,roll);
    }
}

/// At the start pose there is no sign change to bracket on the
/// common rail. At the slower rate, the second intersection with
/// the end cap passes near a corner with nonzero normal speed.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: end contacts of a tumbling cube")]
fn whole_edge_contact_at_a_cap_and_near_a_corner() {
    let tool = crate::brep::block([2.5,-0.5,1.5],[3.5,0.5,2.5]);
    let tol = cad_kernel::geom::tolerance(tool.size());
    for (start,rate,expected) in [(0_f64,0.25,1.200902117),(-5.,0.125,1.376184778)] {
        let roll = [start.to_radians(),5_f64.to_radians()];
        let path = Trajectory::Relative {
            source:Box::new(Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:rate,advance:0.})),
            observer:Box::new(Trajectory::Twist(Screw {origin:[0.,0.5,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.})),
        };
        let body = cad_kernel::swept::closed::closed(&tool,&path,roll,tool.size(),tol).unwrap();
        body.check(tol).unwrap();
        let v = cad_kernel::props::volume(&body);
        assert!((v-expected).abs() < 1e-7*expected,"start {start}, rate {rate}, volume {v}");
        crate::swept_closed::agrees_over(&body,&tool,&path,roll);
    }
}

/// A shallow crossing can oscillate beside the common rail. The
/// polygonal fallback used over 100,000 points for this one edge,
/// making even the volume integral take minutes.
#[test]
fn whole_edge_contact_keeps_the_shallow_branch_compact() {
    use cad_kernel::{EdgeCurve,geom::Curve};
    let tool = crate::brep::block([2.6,-0.4,1.6],[3.4,0.4,2.4]);
    let path = Trajectory::Relative {
        source:Box::new(Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.125,advance:0.})),
        observer:Box::new(Trajectory::Twist(Screw {origin:[0.,0.4,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.})),
    };
    let roll = [-5_f64.to_radians(),5_f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    let body = cad_kernel::sweeps::sweep(&tool,&path,roll,tol).unwrap().built().unwrap();
    body.check(tol).unwrap();
    for edge in body.edges() {
        if let EdgeCurve::Curve(Curve::BSpline(c)) = &edge.curve {
            assert!(c.poles.len() < 1024,"{} poles on a trim edge",c.poles.len());
        }
    }
    let v = cad_kernel::props::volume(&body);
    assert!((v-0.740869203).abs() < 1e-7,"volume {v}");
    crate::swept_closed::agrees_over(&body,&tool,&path,roll);
}

/// A rim can leave less of the intersection traced than remains
/// to reach its triple point. At the smaller side the crossing of
/// the other fan with itself is also too short for the edge seeds.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: two narrow tumbling cube crossings")]
fn ruled_branch_closes_past_a_short_trace_and_a_missed_pinch() {
    let path = tumble();
    let roll = [-75_f64.to_radians(),75_f64.to_radians()];
    for (side,expected) in [(0.79,4.52892593),(0.77,4.28998253)] {
        let center = [3.,0.,2.];
        let tool = crate::brep::block(center.map(|x| x-side/2.),center.map(|x| x+side/2.));
        let tol = cad_kernel::geom::tolerance(tool.size());
        let body = cad_kernel::swept::closed::closed(&tool,&path,roll,tool.size(),tol)
            .unwrap_or_else(|e| panic!("side {side}: {e:?}"));
        body.check(tol).unwrap();
        let v = cad_kernel::props::volume(&body);
        assert!((v-expected).abs() < 1e-6*expected,"side {side}, volume {v}");
        crate::swept_closed::agrees_over(&body,&tool,&path,roll);
    }
}

/// What the general road gives the trim for the cube tumbling `deg` either way, as `closed` gives
/// it: the tool, the motion, the roll, the candidates, their given meetings, and how the trim reads.
fn cube_trimming(deg: f64) -> cad_kernel::swept::dump::Trimming {
    let tool = cube();
    let roll = [-deg.to_radians(),deg.to_radians()];
    let tol = cad_kernel::geom::tolerance(tool.size());
    let path = tumble();
    let (candidates,given) = cad_kernel::swept::general::candidates(&tool,&path,roll,tol).unwrap();
    let size = tool.size();
    let trim = cad_kernel::swept::trim::Trim {resolution:size/32.,hair:(4.*tol).max(1e-6*size),reach:None,plug:false,by_burial:false};
    cad_kernel::swept::dump::Trimming {bar:tool.size(),tool,path,roll,candidates,given,tol,trim}
}

/// What a trim gives (#942 F5): its solid's faces, volume to the bit and report, or its refusal.
fn outcome(trimming: &cad_kernel::swept::dump::Trimming) -> String {
    match trimming.replay() {
        Ok((b,report)) => {
            b.check(trimming.tol).unwrap();
            crate::swept_closed::agrees_over(&b,&trimming.tool,&trimming.path,trimming.roll);
            format!("built: {} faces, volume {:e}, {report:?}",b.faces().len(),cad_kernel::props::volume(&b))
        }
        Err(why) => format!("{why:?}"),
    }
}

/// What a trim replayed from its dump gives (#942 F5): what `trim.replay()` gave, then the same
/// trim written (`dump_trim`), read back (`load_trim`) and replayed giving it alike.
fn replayed_alike(trimming: &cad_kernel::swept::dump::Trimming,name: &str) -> String {
    use cad_kernel::swept::dump::{dump_trim,load_trim};
    let direct = outcome(trimming);
    let dir = std::env::temp_dir().join(format!("{name}-{}",std::process::id()));
    let t = trimming;
    dump_trim(&dir,&t.tool,&t.path,t.roll,&t.candidates,&t.given,t.bar,t.tol,t.trim,&direct).unwrap();
    let loaded = load_trim(&dir).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    let again = outcome(&loaded);
    assert_eq!(again,direct,"replayed from its dump, the trim gives otherwise");
    direct
}

/// **The general road's candidates are written whole** (#942 F5): its walls (`family::Sheet`),
/// the rails and rims along them, and the meetings it gives — each written, read back and written
/// again to the same text, so a trim of them is run again bit for bit apart from the road.
#[test]
fn the_general_roads_candidates_are_written_and_read_back_whole() {
    use cad_kernel::swept::dump::{dump_trim,load_trim,read,write};
    let t = cube_trimming(2.);
    let kinds: std::collections::BTreeSet<&str> = t.candidates.iter().flat_map(|c| c.faces().iter().map(|f| f.surface.kind())).collect();
    assert!(kinds.contains("family"),"the road's walls are face families: {kinds:?}");
    for c in &t.candidates {
        let text = write(c).unwrap();
        let back = read(&text).unwrap();
        assert_eq!(write(&back).unwrap(),text);
    }
    let dir = std::env::temp_dir().join(format!("general-dump-{}",std::process::id()));
    dump_trim(&dir,&t.tool,&t.path,t.roll,&t.candidates,&t.given,t.bar,t.tol,t.trim,"a test").unwrap();
    let loaded = load_trim(&dir).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert_eq!(loaded.given.len(),t.given.len());
    for (g,h) in loaded.given.iter().zip(&t.given) { assert_eq!(g.curves,h.curves); assert_eq!(g.surfaces,h.surfaces) }
    for (k,c) in loaded.candidates.iter().enumerate() { assert_eq!(write(c).unwrap(),write(&t.candidates[k]).unwrap()) }
    assert_eq!(loaded.roll,t.roll);
    assert_eq!(format!("{:?}",loaded.path.pose(0.3).unwrap()),format!("{:?}",t.path.pose(0.3).unwrap()));
    // (and the trim replayed builds what the road built)
    let (built,_) = loaded.replay().unwrap();
    let (direct,_) = t.replay().unwrap();
    assert_eq!(cad_kernel::props::volume(&built),cad_kernel::props::volume(&direct));
    // (and its questions answer from the files: the boundary up through the top lies on a candidate
    // within the tolerance, and a given rail's own point is found on that rail)
    let crossings = loaded.boundary_along([3.,0.,2.6],[0.,0.,1.],0.3,200).unwrap();
    assert_eq!(crossings.len(),1,"{crossings:?}");
    assert_eq!((crossings[0].from,crossings[0].to),(Some(true),Some(false)));
    assert!(crossings[0].on.first().is_some_and(|n| n.off.abs() <= loaded.tol),"{crossings:?}");
    let rail = loaded.given.iter().flat_map(|g| &g.curves).find(|c| c.kind() == "rail").expect("a rail given");
    let d = cad_kernel::geom::curve_domain(rail).unwrap();
    let at = rail.point(0.5*(d[0]+d[1]));
    let near = loaded.through(at,1e-9);
    assert!(near.given.iter().any(|g| g.2 == "rail" && g.3 <= 1e-9),"{:?}",near.given);
    assert!(near.faces.len() >= 2,"a rail stands on both its walls: {:?}",near.faces);
}

/// **A wall's foot held at its domain's bound off its point is searched again** (#880, the gate of
/// `geometry.md`'s near-foot rule's `HELD_STARTS`): the cube tumbling 12° either way, its judge's
/// point read by a foot Newton's method walked from the grid's nearest point to a rim and held
/// there, was refused until that foot was searched again from the nearest four; built, its volume is
/// halfway between the 11° cube's (3.0120) and the 13° cube's (3.2434), each degree adding 0.116.
#[test]
fn a_walls_foot_held_at_its_bound_is_searched_again() {
    let t = cube_trimming(12.);
    let (b,_) = t.replay().unwrap();
    let v = cad_kernel::props::volume(&b);
    assert!((v-0.5*(3.0120+3.2434)).abs() < 1e-3,"{v}");
}

// The trimmed interval ends before a quadratic sheet doubles back.
// Its far end is close in space to u=0. The side of that trim alone
// would accept it. Both signs of the initial tangent and both face
// orientations occur, with a second gap below the cached outline sag.
#[test]
fn a_fold_does_not_extend_a_trim_to_its_other_leaf() {
    use cad_kernel::{build::sheet,geom::{Frame,Surface},nurbs::Net,query::{Located,Place}};
    for gap in [4e-5,2e-6] {
        for drift in [-gap,gap] {
            // S(u,v) = (u(1-u) + drift*u, v, gap*u).
            let poles = [[0.,0.],[0.5*(1.+drift),0.5*gap],[drift,gap]].map(|[x,z]| vec![[x,0.,z],[x,1.,z]]);
            let net = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],poles.to_vec(),None);
            let patch = sheet(net.segment([0.,0.4],[0.,1.])).unwrap();
            let id = patch.face_ids().next().unwrap();
            let mut edit = patch.edit();
            edit.set_face_surface(id,Surface::BSpline(Frame::WORLD,std::sync::Arc::new(net)));
            for _ in 0..2 {
                let b = edit.finish();
                let located = Located::new(&b,1e-9);
                let at = |u| located.face_place(0,b.faces()[0].surface.point([u,0.37]));
                assert_eq!(at(1.),Place::Out,"gap {gap}, drift {drift}");
                assert_eq!(at(gap),Place::In);
                assert_eq!(at(0.),Place::On);
                edit = b.edit();
                edit.flip_face(id);
            }
        }
    }
}

/// **A face's outline is drawn once to each fineness, however many points are read against it**
/// (#1041, `query::Located::finer`): the folded sheet above, sheared along itself so two of its trims
/// run as parabolas in its parameters, its outline their chords. 200 points on its other leaf, each
/// nearer the trim than its first outline tells apart and each at a clearance of its own, are read
/// out, and the chords cut are no more than a few outlines'. Drawn again for every point it was cut
/// in as many outlines as points, and the hypoid gear's cut, one of its faces drawn two thousand
/// times over, ran out of the budget its chords are counted against.
#[test]
fn an_outline_is_drawn_once_to_each_fineness() {
    use cad_kernel::{build::sheet,geom::{Curve,Frame,Surface},nurbs::{BSpline,Net},query::{Located,Place},topo::{Coedge,Face,Pcurve}};
    use cad_kernel::util::meter::{self,Budget,Meter,Stage};
    use std::sync::Arc;
    const GAP: f64 = 2e-6;
    // S(u,v) = (u(1-u) + GAP u, v, GAP u), its trims u = 0, u = 0.4, v = 0 and v = 1
    let poles = [[0.,0.],[0.5*(1.+GAP),0.5*GAP],[GAP,GAP]];
    let plain = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.],poles.map(|[x,z]| vec![[x,0.,z],[x,1.,z]]).to_vec(),None);
    let patch = sheet(plain.segment([0.,0.4],[0.,1.])).unwrap();
    // the same sheet by (u, w), v = w + u²: a trim at a v runs along w = v - u²
    let sheared = [0.,0.,1.].iter().zip(poles).map(|(&up,[x,z])| vec![[x,up-1.,z],[x,up+2.,z]]).collect();
    let sheared = Net::of(2,1,vec![0.,0.,0.,1.,1.,1.],vec![-1.,-1.,2.,2.],sheared,None);
    let bent = |v: f64| Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(
        BSpline::new(2,vec![0.,0.,0.,0.4,0.4,0.4],vec![[0.,v,0.],[0.2,v,0.],[0.4,v-0.16,0.]]).unwrap()))));
    let straight = |u: f64| Pcurve::Line {a:[u,-u*u],b:[u,1.-u*u]};
    let id = patch.face_ids().next().unwrap();
    let face = patch.faces()[0].clone();
    let uses = face.loops[0].iter().zip([bent(0.),straight(0.4),bent(1.),straight(0.)])
        .map(|(c,pcurve)| Coedge {edge:c.edge,reversed:c.reversed,pcurve}).collect();
    let mut edit = patch.edit();
    edit.set_face(id,Face {surface:Surface::BSpline(Frame::WORLD,Arc::new(sheared)),reversed:false,loops:vec![uses],name:face.name.clone()});
    let b = edit.finish();
    let chords = |n: usize| {
        let m = Meter::new(Budget([u64::MAX;7]));
        meter::within(&m,|| {
            let located = Located::new(&b,1e-9);
            for i in 0..n {
                // (each its own clearance: within a hundredth of the others')
                let (u,v) = (1.-1e-8*i as f64/n as f64,0.1+0.8*i as f64/n as f64);
                assert_eq!(located.face_place(0,b.faces()[0].surface.point([u,v-u*u])),Place::Out,"{i}");
            }
            assert_eq!(located.face_place(0,b.faces()[0].surface.point([GAP,0.5])),Place::In);
        });
        m.count(Stage::Outline)
    };
    let (one,many) = (chords(1),chords(200));
    assert!(one > 100 && many <= 3*one,"{one} chords for one point, {many} for 200");
}

/// The 22° cube used to replay a membership refusal where a remote
/// trim across a fold was mistaken for a local edge. Both builds must
/// now agree on the solid and pass the independent membership probes.
#[test]
fn the_cube_tumbling_22_degrees_replays_from_its_dump_alike() {
    let what = replayed_alike(&cube_trimming(22.),"cube-22-dump");
    assert!(what.starts_with("built: "),"{what}");
}

/// Exercise refusal replay independently of which complete sweeps work.
/// Omit a candidate so the boundary cannot close. Keep the exact witness
/// and diagnostic comparison before and after serialization.
#[test]
fn a_refused_trim_replays_from_its_dump_to_the_same_refusal() {
    let mut t = cube_trimming(2.);
    t.candidates.pop().unwrap();
    let why = replayed_alike(&t,"cube-incomplete-dump");
    assert!(why.contains("the boundary is open"),"{why}");
}

/// **The bench's tumbling cube's trim replays from its dump alike** (#942 F5's gate): the cube
/// tumbling 75° either way, its candidates taken some seconds to make, gives the same solid, to the
/// bit, trimmed again from the files — its fans cut into runs, each a wall restricted to its
/// stretches, and every wall written with the number it is shared by. Refused by name from #942 F2
/// until #942 T1d-cube built it.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 50 s: the bench's tumbling cube's candidates made, then its trim twice")]
fn the_bench_tumbling_cubes_trim_replays_from_its_dump_alike() {
    let what = replayed_alike(&cube_trimming(75.),"cube-75-dump");
    assert!(what.starts_with("built: "),"{what}");
}

/// **The bench's cube tumbling 75° either way is built by the general road** (#942 T1d-cube): two of
/// its edges' fans pass back through themselves, each cut into runs, and the runs' crossing is built
/// from the pinch it is born at (`general::handle`), not traced toward it; the walls' feet are read by
/// a bounded Levenberg–Marquardt from the nearest few of a grid (`family::Sheet::newton`,
/// `Sheet::inverse`). Held to membership through its box (a count of 40000 points gives 11.029 ±
/// 0.072 against its 11.0993).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 35 s: the bench's tumbling cube built and read at points")]
fn the_bench_cube_tumbling_75_degrees_is_built_by_the_general_road() {
    let cube = cube();
    let roll = [-75f64.to_radians(),75f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(cube.size());
    let path = tumble();
    let built = cad_kernel::sweeps::sweep(&cube,&path,roll,tol).unwrap().built().unwrap();
    built.check(tol).unwrap();
    let v = cad_kernel::props::volume(&built);
    // (to a ten-millionth: where each foot settles beside the pinches moves it by that much. The
    // reading's own: an inverse pcurve beside a fold read so that its foot stays on the edge, #942
    // `topo`, moved it from 11.0993123 by 7.7e-6, the faces and edges alike — the mesh's volume at
    // sags of 1e-5, 3e-6 and 1e-6 reads 11.0993002, 11.0993144 and 11.0993176, its error falling
    // with the sag toward 11.099319, and cadrs reads 11.0993194: the earlier reading was off)
    assert!((v-11.099319755384721).abs() <= 1e-7*v,"{v}");
    // The shortest ray from this interior point also hits an extension
    // of a neighbouring face across the fold. Counting that hit gives
    // even parity. Exhibit a pose that contains the point independently.
    let p = [2.3716523180562175,0.9941927555356085,2.5411851784671557];
    let local = path.pose(0.212913).unwrap().inverse().point(p);
    for (x,c) in local.into_iter().zip([3.,0.,2.]) { assert!((x-c).abs() < 0.5996) }
    let solid = cad_kernel::query::Located::new(&built,tol);
    assert_eq!(solid.solid_place(p),cad_kernel::query::Place::In);
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// **A meeting left out of what the trim is given is completed from its witness** (#942 F2's gate):
/// the cube tumbling 5° either way, which builds, its fans' second branches beside their rails taken
/// out of the meetings given (`general::beside_rails`'s, the hole the 5° cube once had). The trim
/// reads a piece the missing branch parts — the boundary at one point, off it at another — traces
/// the meeting from where it crosses between them, and builds the solid the whole given builds, to
/// its volume, where it once left the boundary open where no one said.
#[test]
fn a_meeting_left_out_of_the_trim_is_completed_from_its_witness() {
    let whole = cube_trimming(5.);
    let (built,report) = whole.replay().expect("the cube tumbling 5° trims");
    assert_eq!(report.completed,0,"the whole given needs nothing completed");
    let mut t = whole.clone();
    let mut taken = 0;
    for g in &mut t.given {
        if g.curves.iter().any(|c| c.kind() == "rail") {
            let before = g.curves.len();
            g.curves.retain(|c| c.kind() == "rail");
            taken += before-g.curves.len();
        }
    }
    assert!(taken > 0,"a branch beside a rail to take out");
    let (completed,report) = t.replay().expect("the trim completes the branch left out from its witness");
    assert!(report.completed > 0,"a meeting completed");
    let (v,w) = (cad_kernel::props::volume(&built),cad_kernel::props::volume(&completed));
    assert!((v-w).abs() <= 1e-9*v.abs(),"completed, the trim builds {w}, the whole given {v}");
}

/// A rise of `6s + 0.3s²` after `s` turns (brep-bench's `swept/square-thread-at-a-growing-lead`):
/// a lead growing from 6 by 0.6 a turn.
#[derive(Debug)]
struct Rise;

impl Rise { fn of(s: f64) -> f64 { 6.*s+0.3*s*s } }

impl cad_kernel::trajectory::Pace for Rise {
    fn jet(&self,theta: f64) -> Result<[f64;2],cad_kernel::KernelError> {
        let s = theta/std::f64::consts::TAU;
        Ok([Rise::of(s),(6.+0.6*s)/std::f64::consts::TAU])
    }
    fn range(&self,[a,b]: [f64;2]) -> Result<[f64;2],cad_kernel::KernelError> {
        let (s0,s1) = (a.min(b)/std::f64::consts::TAU,a.max(b)/std::f64::consts::TAU);
        let mut vs = vec![Rise::of(s0),Rise::of(s1)];
        if s0 < -10. && -10. < s1 { vs.push(Rise::of(-10.)) }
        Ok([vs.iter().cloned().fold(f64::INFINITY,f64::min),vs.iter().cloned().fold(f64::NEG_INFINITY,f64::max)])
    }
    fn enclose(&self,roll: cad_kernel::util::interval::Interval)
        -> Result<[cad_kernel::util::interval::Interval;2],cad_kernel::util::interval::Error> {
        use cad_kernel::util::interval::{Error,Interval};
        let [a,b] = roll.bounds();
        let [lo,hi] = self.range([a,b]).map_err(|_| Error::InvalidBounds)?;
        let rate = |t: f64| (6.+0.6*t/std::f64::consts::TAU)/std::f64::consts::TAU;
        let wide = |lo: f64,hi: f64| Interval::new(lo-lo.abs()*1e-15-1e-300,hi+hi.abs()*1e-15+1e-300);
        Ok([wide(lo,hi)?,wide(rate(a).min(rate(b)),rate(a).max(rate(b)))?])
    }
}

/// The bar `4 ≤ x ≤ 12, −8 ≤ y ≤ 8, −1 ≤ z ≤ 1` turned about `z` and risen at `Rise`'s pace, seen from
/// a spindle turning back under it (brep-bench's thread at a growing lead).
fn growing_lead() -> (cad_kernel::topo::Brep,Trajectory) {
    let up = [0.,0.,1.];
    let rise = Trajectory::Twist(Screw {origin:[0.;3],axis:up,ratio:0.,advance:std::f64::consts::TAU});
    let tool = Trajectory::Paced {path:Box::new(rise),pace:std::sync::Arc::new(Rise)};
    let spindle = Trajectory::Twist(Screw {origin:[0.;3],axis:up,ratio:-1.,advance:0.});
    (crate::brep::block([4.,-8.,-1.],[12.,8.,1.]),Trajectory::Relative {source:Box::new(tool),observer:Box::new(spindle)})
}

/// **A bar under a screw whose lead grows, a third of a turn, is built by the general road** (#880
/// T1d): its two vertical edges at one radius each sweep the one cylinder, taken as that cylinder
/// (`on_a_cylinder`), and its bottom edge's strip is cut beside the vertex where it leaves the bar
/// posed at the start (`pose_meeting`'s branch from the rim's corner, each end at its own nearest
/// corner). Held to membership.
#[test]
fn a_bar_under_a_growing_lead_a_third_of_a_turn_is_built_by_the_general_road() {
    let (bar,path) = growing_lead();
    let roll = [-90f64.to_radians(),0.5];
    let tol = cad_kernel::geom::tolerance(bar.size());
    let built = cad_kernel::swept::closed::closed(&bar,&path,roll,bar.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    crate::swept_closed::agrees_over(&built,&bar,&path,roll);
}

/// **A rod threaded at a lead that grows along it** (brep-bench `swept/square-thread-at-a-growing-lead`,
/// #880 T1d): the bar carried three and three-quarter turns up the rod at the growing lead, its sweep
/// built by the general road and cut from the rod (`cut_from`), held to the volume and area OCCT and
/// cadrs agree on (to 8e-10 and 2e-10), at a billionth (7.5e-11 off). Once K2's `Curved` at the bar's
/// corner.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 24 s: the growing-lead thread cut from its rod")]
fn a_rod_threaded_at_a_growing_lead_is_its_bench_volume() {
    let (bar,path) = growing_lead();
    let up = [0.,0.,1.];
    let rod = cad_kernel::build::prism(&cad_kernel::build::disc([0.;3],up,5.),0.,20.).unwrap();
    let roll = [-90f64.to_radians(),1260f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(rod.size().max(bar.size()));
    let cut = cad_kernel::graph::cut_from(&rod,&bar,&path,roll,bar.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tolerance_of(&cut)).unwrap();
    let v = cad_kernel::props::volume(&cut);
    let a: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    assert!((v/1324.478271075-1.).abs() <= 1e-9,"the threaded rod's volume {v} against 1324.478271075");
    assert!((a/808.437626175-1.).abs() <= 1e-9,"its surface {a} against 808.437626175");
}

fn tolerance_of(b: &cad_kernel::topo::Brep) -> f64 { cad_kernel::geom::tolerance(b.size()) }

/// **The paths the general road gives lie on both their walls**: each given rail — a vertex's path
/// two fans share, the path where a face's chord reaches an edge of it, over each stretch holding
/// that end — within a millionth of the cube of both surfaces it is given for, read at seventeen
/// points along it. (Not yet held: a wall's meeting with the cube at an end of the roll, marched in
/// the wall's parameters, stands 1.1e-3 off the wall near a corner of the cube there.)
#[test]
fn the_paths_the_general_road_gives_lie_on_both_their_walls() {
    let cube = cube();
    let roll = [-15f64.to_radians(),15f64.to_radians()];
    let tol = cad_kernel::geom::tolerance(cube.size());
    let (candidates,given) = cad_kernel::swept::general::candidates(&cube,&tumble(),roll,tol).unwrap();
    assert!(candidates.len() > 2 && !given.is_empty(),"{} candidates, {} given",candidates.len(),given.len());
    let mut read = 0;
    for g in &given { for c in g.curves.iter().filter(|c| c.defined::<cad_kernel::family::Rail>().is_some()) {
        let [lo,hi] = cad_kernel::geom::curve_domain(c).unwrap();
        for k in 0..=16 {
            let p = c.point(lo+(hi-lo)*k as f64/16.);
            for s in &g.surfaces {
                let q = s.point(s.inverse(p));
                let off = ((q[0]-p[0]).powi(2)+(q[1]-p[1]).powi(2)+(q[2]-p[2]).powi(2)).sqrt();
                assert!(off <= 1e-6*cube.size(),"a {} given {off:e} off a {}, at {p:?} ({k} of 16), its foot {q:?}",c.kind(),s.kind());
            }
        }
        read += 1;
    } }
    assert!(read > 0);
    eprintln!("{} candidates, {read} given rails",candidates.len());
}

/// The bevel pair's frame: `g` along the line where the pitch cones touch, `d` square to it in the
/// xz-plane, and the outer cone distance `15√5`.
fn bevel_frame() -> ([f64;3],[f64;3],f64) {
    let s5 = 5f64.sqrt();
    ([2./s5,0.,1./s5],[-1./s5,0.,2./s5],15.*s5)
}

/// The straight bevel pair's pinion tooth (brep-bench's `gears::bevel_tooth`): the frustum of the
/// pyramid from O over a trapezoid at `15√5 g` — its sides 20° from `d`, π wide at the pitch cone —
/// between the planes square to `g` at `15√5 − 12` and `15√5 + 2`.
fn bevel_tooth() -> cad_kernel::topo::Brep {
    use cad_kernel::build::{kept,prism};
    use cad_kernel::util::space::{add,cross,dot,scale,unit};
    let ((g,d,ae),y) = (bevel_frame(),[0.,1.,0.]);
    let (inner,outer) = (ae-12.,ae+2.);
    let w = |u: f64| std::f64::consts::FRAC_PI_2-u*20f64.to_radians().tan();
    let corners: Vec<[f64;3]> = [(2.5,-w(2.5)),(-2.5,-w(-2.5)),(-2.5,w(-2.5)),(2.5,w(2.5))].iter()
        .map(|&(u,w)| add(add(scale(g,ae),scale(d,u)),scale(y,w))).collect();
    // (a prism along `g` on the trapezoid grown a fifth, kept behind the pyramid's four planes)
    let wide: Vec<[f64;3]> = corners.iter().map(|&c| {
        let c = scale(add(scale(g,ae),scale(add(c,scale(g,-ae)),1.2)),outer/ae);
        add(c,scale(g,inner-dot(c,g)))
    }).collect();
    let section = crate::swept_rings::polygon(&wide);
    let mut tooth = if dot(section.normal,g) > 0. { prism(&section,0.,outer-inner).unwrap() } else { prism(&section,-(outer-inner),0.).unwrap() };
    for k in 0..4 {
        let n = unit(cross(corners[k],corners[(k+1)%4]));
        tooth = kept(&tooth,[0.;3],if dot(n,g) > 0. { n } else { scale(n,-1.) },0.).unwrap();
    }
    tooth
}

/// brep-bench's straight bevel gear cut by its pinion (`swept/straight-bevel-gear-cut-by-its-pinion`):
/// the tooth turning about `x` seen from the gear turning half as fast the other way about `z`, the
/// shafts meeting at O.
fn straight_bevel() -> (cad_kernel::topo::Brep,Trajectory) {
    let pinion = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:-0.5,advance:0.});
    (bevel_tooth(),Trajectory::Relative {source:Box::new(pinion),observer:Box::new(gear)})
}

/// brep-bench's hypoid gear cut by its pinion (`swept/hypoid-gear-cut-by-its-pinion`): the straight
/// bevel case's tooth (`bevel_tooth`) turned about the gear's axis by `φ`
/// (`sin φ = 24/(75 − 5√5)`); and the motion that carries it, the pinion turning about the line
/// through `(0, 12, 0)` along `x` seen from the gear turning `−7/15` as fast about `z`.
fn hypoid_tooth() -> (cad_kernel::topo::Brep,Trajectory) {
    let phi = (24./(75.-5.*5f64.sqrt())).asin();
    let tooth = bevel_tooth().moved(&cad_kernel::geom::Rigid::turn([0.;3],[0.,0.,1.],phi));
    let pinion = Trajectory::Twist(Screw {origin:[0.,12.,0.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:-7./15.,advance:0.});
    (tooth,Trajectory::Relative {source:Box::new(pinion),observer:Box::new(gear)})
}

/// The bevel gear's blank the hypoid's tooth is cut from: the quadrilateral of the points `s g + u d`
/// in the xz-plane turned about `z`.
fn hypoid_blank() -> cad_kernel::topo::Brep {
    use cad_kernel::util::space::{add,scale};
    let (g,d,ae) = bevel_frame();
    let ai = ae-10.;
    let at = |s: f64,u: f64| add(scale(g,s),scale(d,u));
    cad_kernel::build::revolve(&crate::swept_rings::polygon(&[at(ae,-2.),at(ae,6.),at(ai,6.),at(ai,-2.*ai/ae)]),[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// **A flank's wall is read only past its fold, and an edge's fan and its face's wall are given
/// their crossing** (#942 T1d-hypoid): over the stretch of the hypoid's roll where the fold of the
/// tooth's flank enters it through its toe edge, every face family's wall holds no fold within its
/// faces — its sheet's normal `S_u × S_s` keeps one side of the face's middle's over a grid of each
/// face's parameters (read whole, past its fold, the wall doubled back over itself and a meeting
/// traced on it ran 3.8e-2 off both walls) — and some crossing beside a path is given, each lying on
/// both
/// its walls within `ON_CURVE` tolerances (traced, cut and carried on by hand, they were held to a
/// thousand: #1039). How near the crossings lie the gear's cut holds against cadrs's
/// (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`).
#[test]
fn a_flanks_wall_is_read_only_past_its_fold_and_its_crossing_is_given() {
    use cad_kernel::util::space::{cross,dot,distance};
    let (tooth,path) = hypoid_tooth();
    let roll = [-23f64.to_radians(),-18f64.to_radians()];
    let tol = tolerance_of(&hypoid_blank());
    let (candidates,given) = cad_kernel::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    for (k,c) in candidates.iter().enumerate() {
        let located = cad_kernel::query::Located::new(c,tol);
        for (f,face) in c.faces().iter().enumerate() {
            if face.surface.defined::<cad_kernel::family::Sheet>().is_none() { continue }
            let [lo,hi] = located.parameter_box(f);
            let at = |i: usize,j: usize| [lo[0]+(hi[0]-lo[0])*(0.05+0.9*i as f64/8.),lo[1]+(hi[1]-lo[1])*(0.05+0.9*j as f64/8.)];
            let normal = |uv: [f64;2]| { let (_,su,sv) = face.surface.d1(uv); cross(su,sv) };
            let middle = normal(at(4,4));
            for i in 0..=8 { for j in 0..=8 {
                assert!(dot(normal(at(i,j)),middle) > 0.,"candidate {k}'s face {f} ({}) folds within its parameters, at {:?}",face.name,at(i,j));
            } }
        }
    }
    let mut crossings = 0;
    for g in &given { for c in g.curves.iter().filter(|c| matches!(c,cad_kernel::geom::Curve::BSpline(..))) {
        let [lo,hi] = cad_kernel::geom::curve_domain(c).unwrap();
        // (a wall and the tool posed at the roll's end meet in a trace held to what a patch is read to)
        let swept = g.surfaces.iter().all(|s| s.defined::<cad_kernel::family::Sheet>().is_some());
        for s in &g.surfaces {
            // (the nearer of the wall's own foot and one walked along the curve: beside a wall's fold
            // the inverse may stop on its other layer, 8.1e-7 off a point 1e-10 off this one)
            let mut walked: Option<[f64;2]> = None;
            for k in (0..=64).rev() {
                let p = c.point(lo+(hi-lo)*k as f64/64.);
                let own = s.inverse(p);
                let feet = [Some(own),walked.and_then(|w| s.foot_from(p,w))];
                let (foot,off) = feet.into_iter().flatten().map(|uv| (uv,distance(s.point(uv),p))).min_by(|a,b| a.1.total_cmp(&b.1)).unwrap();
                walked = Some(foot);
                assert!(off <= if swept { cad_kernel::tolerant::ON_CURVE } else { 1.01e3 }*tol,"a crossing given {off:e} off a {}, at {p:?} ({k} of 64)",s.kind());
            }
        }
        crossings += 1;
    } }
    assert!(crossings > 0,"no crossing given beside a path");
}

/// One reading of a crossing given beside a path (#1038): the curve's point and how far it stands
/// along the curve from the end nearer the corner it is born at (`from`, chord by chord); for each
/// wall, its foot `(u, s)` walked along the curve, how far off the point stands by it (`off`) and
/// how far that foot stands out of the wall's faces (`out`: past their nearest edge, or less how far
/// within it); and, where asked, what a tool reads beside them (`More`).
#[derive(Debug,Clone,Copy)]
struct Read { point: [f64;3],from: f64,foot: [[f64;2];2],off: [f64;2],out: [Option<f64>;2],more: Option<More> }

/// What a tool reads of a crossing beside `Read`'s (#1038): for each wall, the edge of its faces
/// nearest the walked foot, how far off the point stands by the wall's own `inverse` (`inverse`)
/// and the sine of the wall's two rates at the walked foot (`fold`: its area factor, nought on its
/// fold); and how far off the meeting `a(u, s) = b(u′, s′)` solved in the plane square to the curve
/// there (`meeting`, none where Newton does not settle), and how far that meeting's point stands out
/// of each wall's faces (`truth`: where the crossing the curve stands for lies).
#[derive(Debug,Clone,Copy)]
struct More { edge: [Option<u32>;2],inverse: [f64;2],fold: [f64;2],meeting: Option<f64>,truth: [Option<f64>;2] }

/// **A crossing read against its two walls where a wall's own inverse may not be trusted** (#1038):
/// at `n` places spread evenly along `c` and `n` more crowded geometrically into each end (to a
/// ten-millionth of its parameters), read from the end farther from `corner` to the nearer, each
/// wall's foot found by Newton (`Surface::foot_from`) from the foot before — the first from a grid
/// over the parameters of the wall's faces, held to them — so beside a wall's fold, where the
/// global inverse may settle on its other layer (and reads from the last foot it found), the foot
/// stays on the sheet of the faces the curve parts. Out of a wall's faces is read at that foot
/// against the faces of `cands[i]` (the candidate wall `i` is a face of) on that surface: in none of
/// them (`Located::face_place`), the distance to their nearest edge. With `more`, a tool's readings
/// too (`More`, the wall's own inverse among them): the meeting solved from the two feet, its fourth
/// equation the plane square to the curve through the point (`meeting`).
fn read_crossing(c: &cad_kernel::geom::Curve,walls: &[cad_kernel::geom::Surface;2],
    cands: [Option<&cad_kernel::topo::Brep>;2],corner: [f64;3],n: usize,tol: f64,more: bool) -> Vec<Read> {
    use cad_kernel::query::{Located,Place};
    use cad_kernel::util::space::{distance,dot,normalised,sub};
    let [t0,t1] = cad_kernel::geom::curve_domain(c).unwrap();
    // (from the end farther from the corner to the nearer)
    let (far,near) = if distance(c.point(t0),corner) >= distance(c.point(t1),corner) { (t0,t1) } else { (t1,t0) };
    let mut fs: Vec<f64> = (0..=n).map(|k| k as f64/n as f64).collect();
    for k in 0..n { let g = 10f64.powf(-7.*k as f64/n as f64); fs.push(g); fs.push(1.-g) }
    fs.sort_by(|a,b| a.total_cmp(b));
    fs.dedup();
    let ts: Vec<f64> = fs.iter().map(|f| far+(near-far)*f).collect();
    // the chord length from the near end
    let mut along = vec![0.;ts.len()];
    for k in (0..ts.len()-1).rev() { along[k] = along[k+1]+distance(c.point(ts[k]),c.point(ts[k+1])) }
    let located: [Option<(Located,Vec<usize>)>;2] = std::array::from_fn(|i| cands[i].map(|b| {
        (Located::new(b,tol),(0..b.faces().len()).filter(|&f| b.faces()[f].surface == walls[i]).collect())
    }));
    // (the first foot: Newton from a grid over the parameters of the wall's faces, the nearest kept
    // within their box grown by a hundredth — the global inverse beside a fold may take the other
    // layer, and remembers the last foot it found)
    let first = |i: usize,p: [f64;3]| -> [f64;2] {
        let Some((located,faces)) = located[i].as_ref().filter(|(_,f)| !f.is_empty()) else { return walls[i].inverse(p) };
        let mut bx = [[f64::INFINITY;2],[f64::NEG_INFINITY;2]];
        for &f in faces { let [lo,hi] = located.parameter_box(f); for k in 0..2 { bx[0][k] = bx[0][k].min(lo[k]); bx[1][k] = bx[1][k].max(hi[k]) } }
        let grow: [f64;2] = std::array::from_fn(|k| 1e-2*(bx[1][k]-bx[0][k]));
        let within = |uv: &[f64;2]| (0..2).all(|k| uv[k] >= bx[0][k]-grow[k] && uv[k] <= bx[1][k]+grow[k]);
        let feet = grid_feet(&walls[i],located,faces,p).into_iter().filter(within);
        nearest_foot(&walls[i],p,feet).unwrap_or_else(|| walls[i].inverse(p))
    };
    let mut feet: [[f64;2];2] = std::array::from_fn(|i| first(i,c.point(far)));
    let mut out = Vec::new();
    for (k,&t) in ts.iter().enumerate() {
        let p = c.point(t);
        // (the walked foot standing off by more than `ON_CURVE` tolerances, the nearer of it and one
        // found afresh from the grid: Newton stalls on a fold, its area factor 2e-10 there — the
        // heel's crossing's end on the flank's fold rail read 1.5e-5 off it, the foot left where the
        // curve met the rail, and its grid's foot 3e-9)
        for i in 0..2 {
            if let Some(uv) = walls[i].foot_from(p,feet[i]) { feet[i] = uv }
            if distance(walls[i].point(feet[i]),p) > cad_kernel::tolerant::ON_CURVE*tol {
                let afresh = first(i,p);
                if distance(walls[i].point(afresh),p) < distance(walls[i].point(feet[i]),p) { feet[i] = afresh }
            }
        }
        let off: [f64;2] = std::array::from_fn(|i| distance(walls[i].point(feet[i]),p));
        // how far a point of wall `i` stands out of its faces, past their nearest edge, and that edge
        let out_of = |i: usize,q: [f64;3]| -> Option<(f64,u32)> {
            let (located,faces) = located[i].as_ref()?;
            let b = cands[i]?;
            let (edge,e) = faces.iter().flat_map(|&f| b.faces()[f].loops.iter().flatten()).map(|u| (located.nearest(u.edge.raw(),q).1,u.edge.raw()))
                .min_by(|a,b| a.0.total_cmp(&b.0))?;
            Some((if wall_place(located,faces,q) != Place::Out { -edge } else { edge },e))
        };
        let outside: [Option<(f64,u32)>;2] = std::array::from_fn(|i| out_of(i,walls[i].point(feet[i])));
        let more = more.then(|| {
            let tangent = normalised(c.d1(t).1).unwrap_or([0.;3]);
            let x = [feet[0][0],feet[0][1],feet[1][0],feet[1][1]];
            // the meeting in the plane through `p` square to the curve
            let met = meeting(walls,x,50,1e-3*tol,tol,|pa| (dot(sub(pa,p),tangent),tangent)).map(|(x,_)| {
                let (pa,pb) = (walls[0].point([x[0],x[1]]),walls[1].point([x[2],x[3]]));
                (distance(pa,p),[out_of(0,pa).map(|o| o.0),out_of(1,pb).map(|o| o.0)])
            });
            More {edge:outside.map(|o| o.map(|o| o.1)),inverse:std::array::from_fn(|i| distance(walls[i].point(walls[i].inverse(p)),p)),
                fold:std::array::from_fn(|i| walls[i].area_factor(feet[i])),meeting:met.map(|m| m.0),truth:met.map_or([None;2],|m| m.1)}
        });
        out.push(Read {point:p,from:along[k],foot:feet,off,out:outside.map(|o| o.map(|o| o.0)),more});
    }
    out
}

/// **The meeting of two walls, `a(u, s) = b(u′, s′)`, on a fourth equation** (#1038): Newton on
/// `x = (u, s, u′, s′)` from `x` — `fourth` giving the equation's value at `a`'s point and its
/// gradient there — for `steps` steps at most, until `|a − b|` and the value both stand within
/// `stop`; where it came nearest and its residual there, none where that is farther than a
/// thousandth of `tol`.
fn meeting(walls: &[cad_kernel::geom::Surface;2],mut x: [f64;4],steps: usize,stop: f64,tol: f64,
    fourth: impl Fn([f64;3]) -> (f64,[f64;3])) -> Option<([f64;4],f64)> {
    use cad_kernel::util::space::{dot,norm,sub};
    let mut best: Option<([f64;4],f64)> = None;
    for _ in 0..steps {
        let (pa,au,av) = walls[0].d1([x[0],x[1]]);
        let (pb,bu,bv) = walls[1].d1([x[2],x[3]]);
        let d = sub(pa,pb);
        let (v,g) = fourth(pa);
        let res = norm(d).max(v.abs());
        if best.is_none_or(|b| res < b.1) { best = Some((x,res)) }
        if res <= stop { break }
        let mut j = [au[0],av[0],-bu[0],-bv[0],au[1],av[1],-bu[1],-bv[1],au[2],av[2],-bu[2],-bv[2],dot(g,au),dot(g,av),0.,0.];
        let mut step = [-d[0],-d[1],-d[2],-v];
        if !cad_kernel::util::linalg::lu_solve(4,&mut j,&mut step) { break }
        for k in 0..4 { x[k] += step[k] }
        if !x.iter().all(|v| v.is_finite()) { break }
    }
    best.filter(|b| b.1 <= 1e-3*tol)
}

/// A crossing the general road gives an edge's fan and the wall of a face of it (#1038): the given
/// meeting it is of, the curve, its walls and the candidates each wall is a face of — the fan's
/// first.
type Crossing<'g> = (usize,&'g cad_kernel::geom::Curve,[cad_kernel::geom::Surface;2],[Option<&'g cad_kernel::topo::Brep>;2]);

/// The crossings the general road gives an edge's fan and the wall of a face of it (#1038).
fn fan_crossings<'g>(candidates: &'g [cad_kernel::topo::Brep],given: &'g [cad_kernel::topo::Given]) -> Vec<Crossing<'g>> {
    let of = |s: &cad_kernel::geom::Surface| candidates.iter().find(|c| c.faces().iter().any(|f| f.surface == *s));
    let named = |c: Option<&cad_kernel::topo::Brep>,what: &str| c.is_some_and(|c| c.faces().iter().all(|f| f.name.joined().starts_with(what)));
    let mut out = Vec::new();
    for (g,m) in given.iter().enumerate() {
        let [a,b] = [of(&m.surfaces[0]),of(&m.surfaces[1])];
        let fan = if named(a,"edge") && named(b,"face") { 0 } else if named(b,"edge") && named(a,"face") { 1 } else { continue };
        let walls = [m.surfaces[fan].clone(),m.surfaces[1-fan].clone()];
        let cands = if fan == 0 { [a,b] } else { [b,a] };
        for c in m.curves.iter().filter(|c| c.defined::<cad_kernel::family::Rail>().is_none()) { out.push((g,c,walls.clone(),cands)) }
    }
    out
}

/// The toe's and the heel's corners of the hypoid's flank where its toe edge's and heel edge's
/// fans' crossings with the flank's wall are born (#1038, read from the trim refused).
const HYPOID_CORNERS: [[f64;3];2] = [[18.910841758378854,8.625359215436449,11.445748494988973],[29.745362093,10.213285133,15.461811275]];

/// The chord the trim was given at the toe with the fold's root moved by −8 ulps, from `s` to `P`
/// (#1038).
const TOE_CHORD: [[f64;3];2] = [[18.931190019292767,8.633940647173308,11.457631648072045],
    [18.922657813384212,8.630342758744812,11.452672227614535]];

/// Where the flank's inverse is asked before a point beside the toe is read again (#1038): the
/// toe's corner, `TOE_CHORD`'s ends, and two points beside the corner.
const WARMERS: [[f64;3];5] = [HYPOID_CORNERS[0],TOE_CHORD[0],TOE_CHORD[1],[19.79648845266412,8.998962399927095,11.97330359788752],
    [19.253442000047865,8.767554466697305,11.603729554391068]];

/// A curve's two ends.
fn ends(c: &cad_kernel::geom::Curve) -> [[f64;3];2] {
    let [t0,t1] = cad_kernel::geom::curve_domain(c).unwrap();
    [c.point(t0),c.point(t1)]
}

/// The corner of `HYPOID_CORNERS` nearer `c`'s nearer end, and how far that end stands from it.
fn nearer_corner(c: &cad_kernel::geom::Curve) -> ([f64;3],f64) {
    use cad_kernel::util::space::distance;
    let [a,b] = ends(c);
    HYPOID_CORNERS.iter().map(|&q| (q,distance(a,q).min(distance(b,q)))).min_by(|a,b| a.1.total_cmp(&b.1)).unwrap()
}

/// The crossing beside corner `q` (its nearer end within a hundredth of the tool's `size`) reaching
/// farthest from it.
fn farthest_beside<'c,'g>(crossings: &'c [Crossing<'g>],q: [f64;3],size: f64) -> &'c Crossing<'g> {
    use cad_kernel::util::space::distance;
    let far = |c: &cad_kernel::geom::Curve| { let [a,b] = ends(c); distance(a,q).max(distance(b,q)) };
    crossings.iter().filter(|x| { let (r,gap) = nearer_corner(x.1); r == q && gap <= 1e-2*size })
        .max_by(|x,y| far(x.1).total_cmp(&far(y.1))).expect("no crossing beside the corner")
}

/// The chain of `crossings` from `start`, a crossing with an end on corner `q`, outward: then the
/// one sharing its other end (within `on`), and so on until one runs past `within` of `q`; and its
/// far end.
fn chain_from(crossings: &[Crossing],start: usize,q: [f64;3],on: f64,within: f64) -> (Vec<usize>,[f64;3]) {
    use cad_kernel::util::space::distance;
    let farthest = |k: usize,from: [f64;3]| ends(crossings[k].1).into_iter()
        .max_by(|a,b| distance(*a,from).total_cmp(&distance(*b,from))).unwrap();
    let mut chain = vec![start];
    let mut far = farthest(start,q);
    while distance(far,q) <= within {
        let shares = |j: &usize| !chain.contains(j) && ends(crossings[*j].1).iter().any(|&p| distance(p,far) <= on);
        let Some(next) = (0..crossings.len()).find(shares) else { break };
        far = farthest(next,far);
        chain.push(next);
    }
    (chain,far)
}

/// The worst of a crossing's readings within `within` of the corner, its nearer end `gap` from it:
/// each wall's off and out of each wall's faces, and how far along the curve from that end.
fn worst(reads: &[Read],gap: f64,within: f64) -> ([f64;2],[f64;2],[f64;2],[f64;2]) {
    let mut off = [0f64;2];
    let mut off_at = [0f64;2];
    let mut out = [f64::NEG_INFINITY;2];
    let mut out_at = [0f64;2];
    for r in reads.iter().filter(|r| gap+r.from <= within) { for i in 0..2 {
        if r.off[i] > off[i] { (off[i],off_at[i]) = (r.off[i],r.from) }
        if let Some(a) = r.out[i] { if a > out[i] { (out[i],out_at[i]) = (a,r.from) } }
    } }
    (off,off_at,out,out_at)
}

/// Where a crossing's readings within `within` of the corner stray (`worst`), said of `what`, its
/// nearer end `gap` from the corner: each wall a reading stands farther off than `ON_CURVE`
/// tolerances, and, `out`, where one stands farther out of the fan's faces than `FLAT` tolerances.
fn strays(what: &str,reads: &[Read],gap: f64,within: f64,tol: f64,out: bool) -> Vec<String> {
    let (on,flat) = (cad_kernel::tolerant::ON_CURVE*tol,cad_kernel::tolerant::FLAT*tol);
    let (off,off_at,outside,out_at) = worst(reads,gap,within);
    let mut said: Vec<String> = ["the fan's wall","the flank's wall"].iter().enumerate().filter(|&(i,_)| off[i] > on)
        .map(|(i,wall)| format!("{what} stands {:.2e} off {wall} {:.2e} along it",off[i],off_at[i])).collect();
    if out && outside[0] > flat { said.push(format!("{what} stands {:.2e} out of the fan's face {:.2e} along it",outside[0],out_at[0])) }
    said
}

/// **Where the crossings given beside the hypoid's corners stray** (#1038): of the general road's
/// candidates over `roll`, each crossing given an edge's fan and the wall of a face of it whose
/// nearer end stands within a hundredth of the tool's size of a corner of `HYPOID_CORNERS` (the
/// reach a traced branch was once carried on to its corner from) read by `read_crossing`
/// within that reach: how many were read, and each wall a reading stands farther off than
/// `ON_CURVE` tolerances — and, of a crossing ending on the corner (within `ON_CURVE` tolerances of
/// it), where a reading stands farther out of the fan's faces than `FLAT` tolerances.
fn strays_beside_corners(roll: [f64;2]) -> (usize,Vec<String>) {
    let (tooth,path) = hypoid_tooth();
    let tol = tolerance_of(&hypoid_blank());
    let within = 1e-2*tooth.size();
    let (candidates,given) = cad_kernel::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let on = cad_kernel::tolerant::ON_CURVE*tol;
    let mut read = 0;
    let mut said = Vec::new();
    for (g,c,walls,cands) in &fan_crossings(&candidates,&given) {
        let (q,gap) = nearer_corner(c);
        if gap > within { continue }
        read += 1;
        let what = format!("given {g}'s {}, its end {gap:.1e} from {q:?},",c.kind());
        said.extend(strays(&what,&read_crossing(c,walls,*cands,q,64,tol,false),gap,within,tol,gap <= on));
    }
    (read,said)
}

/// **The crossings given beside a corner, chained from it** (#1038): of the general road's
/// candidates over `roll`, the crossings an edge's fan and the wall of a face of it are given, each
/// chain from corner `q` outward (`chain_from`, until one runs past a hundredth of the tool's size)
/// and each piece read by `read_crossing` within that reach: its kind and ends, and where a reading
/// stands farther than `ON_CURVE` tolerances off either wall or than `FLAT` tolerances out of the
/// fan's faces; and whether it runs past that reach.
fn chains_from_corner(roll: [f64;2],q: [f64;3]) -> Vec<(Vec<String>,Vec<String>,bool)> {
    use cad_kernel::util::space::distance;
    let (tooth,path) = hypoid_tooth();
    let tol = tolerance_of(&hypoid_blank());
    let within = 1e-2*tooth.size();
    let (candidates,given) = cad_kernel::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let on = cad_kernel::tolerant::ON_CURVE*tol;
    let crossings = fan_crossings(&candidates,&given);
    (0..crossings.len()).filter(|&k| ends(crossings[k].1).iter().any(|&p| distance(p,q) <= on)).map(|start| {
        let (chain,far) = chain_from(&crossings,start,q,on,within);
        let (mut pieces,mut said) = (Vec::new(),Vec::new());
        for &k in &chain {
            let (g,c,walls,cands) = &crossings[k];
            let [a,b] = ends(c);
            let what = format!("given {g}'s {} from {a:?} to {b:?}",c.kind());
            said.extend(strays(&what,&read_crossing(c,walls,*cands,q,64,tol,false),distance(a,q).min(distance(b,q)),within,tol,true));
            pieces.push(what);
        }
        (pieces,said,distance(far,q) > within)
    }).collect()
}

/// **The toe's crossing is one curve from its corner, within the fan's face** (#1038, #1039): over −27° to −19° of the hypoid's roll — the toe edge's fan's face
/// over −24.5° to −20.9°, the toe corner its flank's fold passes its toe edge at — a chain of the
/// crossings the toe edge's fan and the flank's wall are given runs from that corner out past a
/// hundredth of the tool's size (0.197), every piece within `ON_CURVE` tolerances (7.0e-7) of each
/// wall and no farther than `FLAT` tolerances (1.4e-6) out of the fan's faces there
/// (`chains_from_corner`, `read_crossing`: beside the flank's fold, its area factor down to 1e-10,
/// the global inverse may take the other layer and Newton stall). Toward the corner the walls meet
/// ever more shallowly and the trace may fall either side of the fan's rail; run out across it,
/// the fan's face is not parted and the trim refuses
/// (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`). Marched outward from the corner on the
/// motion itself (#1039, `general::born`), the crossing is one curve and lies in the face. (Before:
/// the trace stopped 1.8e-5 short and was carried on to the corner 6.1e-6 out of the fan's face; then
/// ended on the flank's fold rail 1.5e-2 out and run on along it.)
#[test]
fn the_toes_crossing_is_told_from_the_rails_beside_it() {
    let chains = chains_from_corner([-27f64.to_radians(),-19f64.to_radians()],HYPOID_CORNERS[0]);
    let said = chains.iter().map(|(p,s,r)| format!("{}{}\n  {}",p.join("\n then "),if *r { "" } else { ", short" },s.join("\n  "))).collect::<Vec<_>>().join("\n");
    assert!(chains.iter().any(|(_,s,r)| *r && s.is_empty()),"no chain from the toe's corner lies on both walls within the fan's face:\n{said}");
}

/// **Every crossing an edge's fan and its face's wall are given beside a corner lies on both, within
/// the fan's face** (#1038): the fast test's reading (`strays_beside_corners`) over −30° to −15°,
/// nothing left out. (Before #1039 two branches traced from a seed on the next stretch's rail 2.3e-2
/// from the toe corner stood 4.4e-6 and 8.5e-6 off both walls 4.9e-2 along it, and this was red.)
#[test]
fn an_edges_fan_and_its_faces_wall_are_given_crossings_beside_the_corner_on_both_within_the_fans_face() {
    let (read,strays) = strays_beside_corners([-30f64.to_radians(),-15f64.to_radians()]);
    assert!(read > 0,"no crossing given beside a corner");
    assert!(strays.is_empty(),"of {read} crossings beside a corner:\n{}",strays.join("\n"));
}

/// **The hypoid's crossings beside its corners lie on both their walls, within the fan's face, over
/// its whole roll** (#1038): `strays_beside_corners` over −70° to 70°, the roll the tooth space is
/// cut over (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`), nothing left out, its candidates
/// made in 9.5 s: each marched from its corner. (Before, the toe's, traced to 5.7e-8 of its corner, ran 2.8e-5 out of
/// the toe edge's fan's face across its rail 4.2e-3 behind that end; the heel's, carried on to its
/// corner, 8.5e-6 out.)
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 20 s: the hypoid's candidates over its whole roll")]
fn the_hypoids_crossings_beside_its_corners_lie_on_both_within_the_fans_face() {
    let (read,strays) = strays_beside_corners([-70f64.to_radians(),70f64.to_radians()]);
    assert!(read > 0,"no crossing given beside a corner");
    assert!(strays.is_empty(),"of {read} crossings beside a corner:\n{}",strays.join("\n"));
}

/// The roll in degrees `$SOLVENT_ROLL` names (`lo,hi`), or `default`, in radians (#1038's tools).
fn roll_of_env(default: &str) -> [f64;2] {
    let roll = std::env::var("SOLVENT_ROLL").unwrap_or(default.into());
    let roll: Vec<f64> = roll.split(',').map(|v| v.trim().parse::<f64>().unwrap().to_radians()).collect();
    [roll[0],roll[1]]
}

/// **A tool: the crossings of an edge's fan and its face's wall read** (#1038): over the roll in
/// degrees `$SOLVENT_ROLL` (`lo,hi`; −25,−20 by default), or of the trim dumped into
/// `$SOLVENT_REPLAY`, each crossing near a corner of `HYPOID_CORNERS` read by `read_crossing` and
/// its readings within `$SOLVENT_NEAR` (0.1) of the corner printed, from the corner out.
#[test]
#[ignore = "a tool: the hypoid's fans' crossings read against their walls, #1038"]
fn the_hypoid_fans_crossings_read() {
    let tol = tolerance_of(&hypoid_blank());
    let near: f64 = std::env::var("SOLVENT_NEAR").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1);
    let (candidates,given) = match std::env::var("SOLVENT_REPLAY") {
        Ok(dir) => { let t = cad_kernel::swept::dump::load_trim(std::path::Path::new(&dir)).unwrap(); (t.candidates,t.given) }
        Err(_) => {
            let roll = roll_of_env("-25,-20");
            let (tooth,path) = hypoid_tooth();
            let at = std::time::Instant::now();
            let made = cad_kernel::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
            println!("candidates over {roll:?} in {:.1} s",at.elapsed().as_secs_f64());
            made
        }
    };
    println!("tol {tol:e}, ON_CURVE tol {:e}",cad_kernel::tolerant::ON_CURVE*tol);
    for (g,c,walls,cands) in fan_crossings(&candidates,&given) {
        let (q,gap) = nearer_corner(c);
        let [a,b] = ends(c);
        println!("\ngiven {g}: a {} from {a:?} to {b:?}, its nearer end {gap:.2e} from {q:?}",c.kind());
        let reads = read_crossing(c,&walls,cands,q,64,tol,true);
        let (off,off_at,out,out_at) = worst(&reads,0.,f64::INFINITY);
        println!("  worst: off fan {:.2e} at {:.2e}, off flank {:.2e} at {:.2e}; out of fan's face {:.2e} at {:.2e}, of flank's {:.2e} at {:.2e}",
            off[0],off_at[0],off[1],off_at[1],out[0],out_at[0],out[1],out_at[1]);
        if gap > near { continue }
        if let Some(b) = cands[0] {
            let at = |p: [f64;3]| walls[0].foot_from(p,walls[0].inverse(p)).unwrap_or([f64::NAN;2]);
            for f in (0..b.faces().len()).filter(|&f| b.faces()[f].surface == walls[0]) {
                for u in b.faces()[f].loops.iter().flatten() {
                    let e = &b.edges()[u.edge.index()];
                    let [p0,p1] = e.v.map(|v| b.vertices()[v.index()].p);
                    let gap = cad_kernel::util::space::distance(p0,q).min(cad_kernel::util::space::distance(p1,q));
                    if gap > near { continue }
                    println!("  fan's face {f} ({}) edge {}: {:?} from {p0:?} (u, s) {:?} to {p1:?} {:?}",b.faces()[f].name,u.edge,
                        match &e.curve { cad_kernel::topo::EdgeCurve::Curve(c) => c.kind(),_ => "degenerate" },at(p0),at(p1));
                }
            }
        }
        println!("  {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>12} {:>13} {}","from","off fan","off flank","inv fan","inv flank","meeting","true fan","true fl","out fan","out flank","fold fan","fold fl","fan u","fan s","edges");
        let f = |x: Option<f64>| x.map_or("-".into(),|v| format!("{v:.2e}"));
        for r in reads.iter().rev().filter(|r| r.from <= near) {
            let m = r.more.unwrap();
            println!("  {:9.2e} {:9.2e} {:9.2e} {:9.2e} {:9.2e} {:>9} {:>9} {:>9} {:>9} {:>9} {:9.2e} {:9.2e} {:12.9} {:13.10} {:?}",r.from,r.off[0],r.off[1],
                m.inverse[0],m.inverse[1],f(m.meeting),f(m.truth[0]),f(m.truth[1]),f(r.out[0]),f(r.out[1]),m.fold[0],m.fold[1],r.foot[0][0],r.foot[0][1],m.edge);
        }
    }
}

/// Newton's feet of `p` on wall `s` from a grid over the parameters of each of its faces `faces`
/// (#1038; beside a fold the global inverse may take the other layer).
fn grid_feet(s: &cad_kernel::geom::Surface,located: &cad_kernel::query::Located,faces: &[usize],p: [f64;3]) -> Vec<[f64;2]> {
    faces.iter().flat_map(|&f| {
        let [lo,hi] = located.parameter_box(f);
        (0..=8).flat_map(move |i| (0..=8).map(move |j| [lo[0]+(hi[0]-lo[0])*i as f64/8.,lo[1]+(hi[1]-lo[1])*j as f64/8.]))
    }).filter_map(|g| s.foot_from(p,g)).collect()
}

/// The foot of `feet` on `s` nearest `p`.
fn nearest_foot(s: &cad_kernel::geom::Surface,p: [f64;3],feet: impl Iterator<Item = [f64;2]>) -> Option<[f64;2]> {
    feet.map(|uv| (uv,cad_kernel::util::space::distance(s.point(uv),p))).min_by(|x,y| x.1.total_cmp(&y.1)).map(|x| x.0)
}

/// The foot of `p` on wall `s` among its faces `faces`: the nearest of `grid_feet`.
fn grid_foot(s: &cad_kernel::geom::Surface,located: &cad_kernel::query::Located,faces: &[usize],p: [f64;3]) -> Option<[f64;2]> {
    nearest_foot(s,p,grid_feet(s,located,faces,p).into_iter())
}

/// Where `p` stands against a wall's faces `faces` of `located` (#1038): in if in any of them, else
/// on if on any.
fn wall_place(located: &cad_kernel::query::Located,faces: &[usize],p: [f64;3]) -> cad_kernel::query::Place {
    use cad_kernel::query::Place;
    let places: Vec<Place> = faces.iter().map(|&f| located.face_place(f,p)).collect();
    if places.contains(&Place::In) { Place::In } else if places.contains(&Place::On) { Place::On } else { Place::Out }
}

/// One station of the exact meeting of two walls beside a corner `q` (#1038): `x = (u, s, u′, s′)`
/// solving `a(u, s) = b(u′, s′)` with the point `r` from `q`, by Newton from `x` (`meeting`); the
/// solution and the residual `|a − b|` it settled to, none where it does not settle.
fn exact_meeting(walls: &[cad_kernel::geom::Surface;2],q: [f64;3],r: f64,x: [f64;4],tol: f64) -> Option<([f64;4],f64)> {
    use cad_kernel::util::space::{distance,scale,sub};
    meeting(walls,x,80,1e-15*q.iter().map(|v| v.abs()).fold(1.,f64::max),tol,|pa| {
        let rq = distance(pa,q);
        (rq-r,scale(sub(pa,q),1./rq.max(1e-300)))
    })
}

/// **A point of a face beside its wall's fold is read where it lies, whatever was read before**
/// (#1038, `query::Located::face_place`): the exact meeting of the hypoid's toe edge's fan and its
/// flank's wall (`exact_meeting`), from 6e-2 of the toe's corner in to 1.5e-3 — inside both walls'
/// faces by 4 tolerances and more (off the fan's rail `0.18 r²`, off the flank's fold rail
/// `0.06 r²`) — each point read in both faces, by a `Located` made afresh, cold and after the
/// flank's inverse is asked at points elsewhere beside the corner; and the points of a chord along
/// the flank's fold read alike from no start and after each such reading alone. (Before: from 6.0e-3 in, where
/// the meeting stands 24 tolerances inside the fold rail, the flank's reading beside the rail took
/// its foot by Newton from the rail's own point, where the wall's rates are parallel and Newton
/// stalls, 2.1e-6 off — accepted as on the wall, within a millionth of its size — and read the
/// side by rounding: out at 6.0e-3 and 2.4e-3, cold and warmed. And the chord the trim was given
/// at the toe with the fold's root moved by −8 ulps, each of its seven points between its ends
/// read from no start the thread keeps (`util::warm::forget`) and again once the flank's inverse
/// has been asked at one point beside the corner: read in cold, its points 1 to 4 and 6 of 8 read
/// out after the inverse at the corner, and its point 6 after the inverse at the far end of the
/// fan's rail — the wall's inverse starting from the last foot found.)
#[test]
fn a_point_of_a_face_beside_its_walls_fold_is_read_where_it_lies_whatever_was_read_before() {
    use cad_kernel::query::{Located,Place};
    use cad_kernel::util::space::{add,distance,scale,sub};
    let tol = tolerance_of(&hypoid_blank());
    let q = HYPOID_CORNERS[0];
    let (tooth,path) = hypoid_tooth();
    let (candidates,given) = cad_kernel::swept::general::candidates(&tooth,&path,[-27f64.to_radians(),-19f64.to_radians()],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let crossings = fan_crossings(&candidates,&given);
    let (_,c,walls,cands) = farthest_beside(&crossings,q,tooth.size());
    let brs = [cands[0].unwrap(),cands[1].unwrap()];
    let faces: [Vec<usize>;2] = std::array::from_fn(|w| (0..brs[w].faces().len()).filter(|&f| brs[w].faces()[f].surface == walls[w]).collect());
    let place = |w: usize,p: [f64;3]| -> Place { wall_place(&Located::new(brs[w],tol),&faces[w],p) };
    // the meeting's points, by Newton on spheres about the corner from the crossing's point 6e-2 out
    // (the stations of `the_exact_meeting_beside_a_corner_read`, those 1.5e-3 and more from the corner)
    let (from,least,stations) = (6e-2,1e-9,40);
    let [t0,t1] = cad_kernel::geom::curve_domain(c).unwrap();
    let t = (0..=4096).map(|k| t0+(t1-t0)*k as f64/4096.).min_by(|x,y| (distance(c.point(*x),q)-from).abs().total_cmp(&(distance(c.point(*y),q)-from).abs())).unwrap();
    let feet: [[f64;2];2] = std::array::from_fn(|w| grid_foot(&walls[w],&Located::new(brs[w],tol),&faces[w],c.point(t)).unwrap());
    let mut x = [feet[0][0],feet[0][1],feet[1][0],feet[1][1]];
    let mut points: Vec<(f64,[[f64;3];2])> = Vec::new();
    let r_of = |k: f64| from*(least/from).powf(k/(stations-1) as f64);
    for k in (0..stations).take_while(|&k| r_of(k as f64) >= 1.5e-3) {
        for j in 1..=16 {
            let r = if k == 0 { from } else { r_of(k as f64-1.+j as f64/16.) };
            x = exact_meeting(walls,q,r,x,tol).unwrap_or_else(|| panic!("the meeting is not solved {r:e} from the corner")).0;
        }
        points.push((distance(walls[0].point([x[0],x[1]]),q),[walls[0].point([x[0],x[1]]),walls[1].point([x[2],x[3]])]));
    }
    // and the points of the chord given at −8 ulps, laid on the flank's sheet
    let [s_,p_] = TOE_CHORD;
    let chord: Vec<[f64;3]> = (1..8).map(|k| { let y = add(p_,scale(sub(s_,p_),k as f64/8.)); walls[1].point(grid_foot(&walls[1],&Located::new(brs[1],tol),&faces[1],y).unwrap()) }).collect();
    let mut wrong = Vec::new();
    for warmer in std::iter::once(None).chain(WARMERS.iter().map(Some)) {
        if let Some(&w) = warmer { let _ = walls[1].inverse(w); }
        for &(r,pts) in &points { for w in 0..2 {
            let got = place(w,pts[w]);
            if got != Place::In { wrong.push(format!("the meeting {r:.2e} from the corner read {got:?} in {} after {warmer:?}",["the fan's faces","the flank's faces"][w])) }
        } }
    }
    // each of the chord's points read from no start this thread keeps, and again after the
    // flank's inverse is asked at each point of `WARMERS` alone
    let forget = cad_kernel::util::warm::forget;
    for (k,&y) in chord.iter().enumerate() {
        forget();
        let cold = place(1,y);
        for &w in &WARMERS {
            forget();
            let _ = walls[1].inverse(w);
            let warmed = place(1,y);
            if warmed != cold { wrong.push(format!("the chord's point {} of 8 read {warmed:?} after the flank's inverse at {w:?}, {cold:?} cold",k+1)) }
        }
    }
    assert!(wrong.is_empty(),"{}",wrong.join("\n"));
}

/// **A tool: the exact meeting of an edge's fan and its face's wall beside a corner read** (#1038):
/// over the roll in degrees `$SOLVENT_ROLL` (−27,−19 by default), beside the corner
/// `HYPOID_CORNERS[$SOLVENT_CORNER]` (0, the toe), the meeting of the fan's and the flank's walls
/// solved exactly (`exact_meeting`) on spheres about the corner from `$SOLVENT_FROM` (6e-2) in to
/// as near as Newton holds, 40 stations spread geometrically: where it stands against each wall's
/// faces and each edge of them through the corner, the walls' sine and the meeting's reach there,
/// how far each such edge's nearest point stands from the other wall, the walls' own inverses there
/// and `face_place`'s foot beside the nearest edge; then the points of the chord the trim refused at
/// the toe (the root moved by −8 ulps) read against the flank's faces cold and after the wall's
/// inverse is asked elsewhere.
#[test]
#[ignore = "a tool: the exact meeting beside a corner of the hypoid, #1038"]
fn the_exact_meeting_beside_a_corner_read() {
    use cad_kernel::query::{Located,Place};
    use cad_kernel::topo::EdgeCurve;
    use cad_kernel::util::space::{cross,distance,dot,norm,normalised};
    let tol = tolerance_of(&hypoid_blank());
    let roll = roll_of_env("-27,-19");
    let corner: usize = std::env::var("SOLVENT_CORNER").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let from: f64 = std::env::var("SOLVENT_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(6e-2);
    let least: f64 = std::env::var("SOLVENT_LEAST").ok().and_then(|v| v.parse().ok()).unwrap_or(1e-9);
    let q = HYPOID_CORNERS[corner];
    let (tooth,path) = hypoid_tooth();
    let (candidates,given) = cad_kernel::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let crossings = fan_crossings(&candidates,&given);
    let (_,c,walls,cands) = farthest_beside(&crossings,q,tooth.size());
    let (a,b) = (cands[0].unwrap(),cands[1].unwrap());
    let located = [Located::new(a,tol),Located::new(b,tol)];
    let faces: [Vec<usize>;2] = std::array::from_fn(|w| { let br = [a,b][w]; (0..br.faces().len()).filter(|&f| br.faces()[f].surface == walls[w]).collect() });
    println!("tol {tol:e}; the fan's faces {:?}, the flank's {:?}",faces[0].iter().map(|&f| &a.faces()[f].name).collect::<Vec<_>>(),faces[1].iter().map(|&f| &b.faces()[f].name).collect::<Vec<_>>());
    // each wall's edges through the corner
    let mut edges: Vec<(usize,u32,String)> = Vec::new();
    for w in 0..2 {
        let br = [a,b][w];
        let mut seen = std::collections::BTreeSet::new();
        for &f in &faces[w] { for u in br.faces()[f].loops.iter().flatten() {
            let e = &br.edges()[u.edge.index()];
            let ends = e.v.map(|v| br.vertices()[v.index()].p);
            if !ends.iter().any(|&p| distance(p,q) <= 4.*tol) || !seen.insert(u.edge) { continue }
            let far = if distance(ends[0],q) <= distance(ends[1],q) { ends[1] } else { ends[0] };
            let name = format!("{}{}",["F","W"][w],edges.iter().filter(|x| x.0 == w).count());
            println!("{name}: {} edge {} of face {} ({}), on to {far:?}, {:.3e} long",["the fan's","the flank's"][w],e.curve.kind(),f,br.faces()[f].name,distance(far,q));
            edges.push((w,u.edge.raw(),name));
        } }
    }
    let place = |w: usize,p: [f64;3]| -> Place { wall_place(&located[w],&faces[w],p) };
    let pl = |p: Place| match p { Place::In => "in",Place::On => "on",Place::Out => "OUT" };
    // each wall's normal at its faces' middle: which layer a foot stands on
    let middle: [[f64;3];2] = std::array::from_fn(|w| {
        let [lo,hi] = located[w].parameter_box(faces[w][0]);
        let (_,su,sv) = walls[w].d1([0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])]);
        cross(su,sv)
    });
    // the seed: the crossing's point `from` from the corner
    let [t0,t1] = cad_kernel::geom::curve_domain(c).unwrap();
    let t = (0..=4096).map(|k| t0+(t1-t0)*k as f64/4096.).min_by(|x,y| (distance(c.point(*x),q)-from).abs().total_cmp(&(distance(c.point(*y),q)-from).abs())).unwrap();
    let p0 = c.point(t);
    let fa = grid_foot(&walls[0],&located[0],&faces[0],p0).unwrap();
    let fb = grid_foot(&walls[1],&located[1],&faces[1],p0).unwrap();
    let mut x = [fa[0],fa[1],fb[0],fb[1]];
    let stations = 40;
    let r_of = |k: f64| from*(least/from).powf(k/(stations-1) as f64);
    let names: Vec<&str> = edges.iter().map(|e| e.2.as_str()).collect();
    println!("{:>9} {:>8} {:>9} {:>9} {:>4} {:>4} {:>6} {} | rails' gaps: {}","r","resid","sine","reach","fan","flk","layer",
        names.iter().map(|n| format!("{n:>10}")).collect::<String>(),
        edges.iter().map(|e| format!("{:>10}",format!("{}↔other",e.2))).collect::<String>());
    for k in 0..stations {
        // (each station approached in sixteen steps from the last)
        let mut held = true;
        for j in 1..=16 {
            let r = if k == 0 { from } else { r_of(k as f64-1.+j as f64/16.) };
            match exact_meeting(walls,q,r,x,tol) { Some((y,_)) => x = y,None => { held = false; break } }
        }
        let r = r_of(k as f64);
        let Some((y,res)) = exact_meeting(walls,q,r,x,tol).filter(|_| held) else { println!("{r:9.2e} Newton does not settle"); break };
        x = y;
        let m = walls[0].point([x[0],x[1]]);
        let mb = walls[1].point([x[2],x[3]]);
        let (_,au,av) = walls[0].d1([x[0],x[1]]);
        let (_,bu,bv) = walls[1].d1([x[2],x[3]]);
        let (na,nb) = (normalised(cross(au,av)).unwrap(),normalised(cross(bu,bv)).unwrap());
        let sine = norm(cross(na,nb));
        let reach = cad_kernel::tolerant::on_meeting(tol,sine);
        let layer = dot(cross(bu,bv),middle[1]).signum()*walls[1].area_factor([x[2],x[3]]);
        let gaps: String = edges.iter().map(|&(w,e,_)| format!("{:>10.2e}",located[w].nearest(e,[m,mb][w]).1)).collect();
        // each edge's nearest point to the meeting, and its distance from the other wall
        let rails: String = edges.iter().map(|&(w,e,_)| {
            let br = [a,b][w];
            let (te,_) = located[w].nearest(e,m);
            let EdgeCurve::Curve(cv) = &br.edges()[e as usize].curve else { return format!("{:>10}","-") };
            let f = cv.point(te);
            let o = 1-w;
            let hint = if o == 0 { [x[0],x[1]] } else { [x[2],x[3]] };
            let off = walls[o].foot_from(f,hint).map_or(f64::NAN,|uv| distance(walls[o].point(uv),f));
            format!("{off:>10.2e}")
        }).collect();
        // (the walls' own inverses at the meeting: how far off their feet stand, and how far in their
        // parameters from the meeting's)
        let inv: String = (0..2).map(|w| { let p = [m,mb][w]; let uv = walls[w].inverse(p); let e = if w == 0 { [x[0],x[1]] } else { [x[2],x[3]] };
            format!(" {:.1e}/{:.1e}",distance(walls[w].point(uv),p),(uv[0]-e[0]).abs().max((uv[1]-e[1]).abs())) }).collect();
        // (`face_place`'s reading beside an edge: the nearest edge of the wall's faces, the foot by
        // `inverse_near` from the edge's point there, how far off it stands and on which layer)
        let near: String = (0..2).map(|w| {
            let (br,p) = ([a,b][w],[m,mb][w]);
            let Some((d,f,u,t)) = faces[w].iter().flat_map(|&f| br.faces()[f].loops.iter().flatten().map(move |u| (f,u)))
                .map(|(f,u)| { let (t,d) = located[w].nearest(u.edge.raw(),p); (d,f,u,t) }).min_by(|x,y| x.0.total_cmp(&y.0)) else { return String::new() };
            let e = &br.edges()[u.edge.index()];
            let hint = u.pcurve.at(t,e,&br.faces()[f].surface,br.vertices());
            let raw = walls[w].inverse_near(p,hint);
            let (_,su,sv) = walls[w].d1(raw);
            format!(" e{} {d:.1e} {:.1e} {:+.0e}",u.edge,distance(walls[w].point(raw),p),dot(cross(su,sv),middle[w]).signum()*walls[w].area_factor(raw))
        }).collect();
        println!("{r:9.2e} {res:8.1e} {sine:9.2e} {reach:9.2e} {:>4} {:>4} {layer:6.0e} {gaps} | {rails} |{inv} |{near}",pl(place(0,m)),pl(place(1,mb)));
    }
    // (whether `face_place` reads the same point alike cold and warmed: the k = −8 chord's middle,
    // from `s` to `P`, against the flank's faces, read afresh and after the wall's inverse is asked
    // elsewhere)
    let [s_,p_] = TOE_CHORD;
    let mut probes = vec![("mid",cad_kernel::util::space::scale(cad_kernel::util::space::add(s_,p_),0.5))];
    for k in 1..8 { probes.push(("chord",cad_kernel::util::space::add(p_,cad_kernel::util::space::scale(cad_kernel::util::space::sub(s_,p_),k as f64/8.)))) }
    for (what,x) in probes {
        let foot = grid_foot(&walls[1],&located[1],&faces[1],x).unwrap();
        let on_sheet = walls[1].point(foot);
        let cold = { let l = Located::new(b,tol); faces[1].iter().map(|&f| pl(l.face_place(f,on_sheet))).collect::<Vec<_>>() };
        let warmed: Vec<Vec<&str>> = WARMERS.iter().map(|&w| { let _ = walls[1].inverse(w); let l = Located::new(b,tol); faces[1].iter().map(|&f| pl(l.face_place(f,on_sheet))).collect() }).collect();
        println!("{what} {on_sheet:?} ({:.1e} off the sheet, layer {:+.0e}): cold {cold:?}, warmed {warmed:?}",distance(on_sheet,x),
            { let (_,su,sv) = walls[1].d1(foot); dot(cross(su,sv),middle[1]).signum()*walls[1].area_factor(foot) });
    }
}

/// **A tool: the hypoid's tooth space read beside its corners** (#1038): the cut built as
/// `the_hypoid_gears_tooth_space_is_cut_by_its_pinion` builds it, and each vertex and edge within
/// `$SOLVENT_NEAR` (5e-2) of a corner of `HYPOID_CORNERS` printed, with the faces each edge bounds.
#[test]
#[ignore = "a tool: the hypoid's cut beside its corners, #1038"]
fn the_hypoid_cut_beside_its_corners_read() {
    use cad_kernel::util::space::distance;
    let near: f64 = std::env::var("SOLVENT_NEAR").ok().and_then(|v| v.parse().ok()).unwrap_or(5e-2);
    let (tooth,path) = hypoid_tooth();
    let blank = hypoid_blank();
    let tol = tolerance_of(&blank);
    let cut = cad_kernel::graph::cut_from(&blank,&tooth,&path,[-70f64.to_radians(),70f64.to_radians()],0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let v = cad_kernel::props::volume(&cut);
    let a: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    println!("volume {v:?} area {a:?}, {} faces",cut.faces().len());
    for q in HYPOID_CORNERS {
        println!("beside {q:?}:");
        for (i,x) in cut.vertices().iter().enumerate() { if distance(x.p,q) <= near { println!("  vertex {i} {:?} {:.3e} from it",x.p,distance(x.p,q)) } }
        for (i,e) in cut.edges().iter().enumerate() {
            let [p0,p1] = e.v.map(|v| cut.vertices()[v.index()].p);
            let mid = match &e.curve { cad_kernel::topo::EdgeCurve::Curve(c) => c.point(0.5*(e.t[0]+e.t[1])),_ => p0 };
            if [p0,p1,mid].iter().all(|&p| distance(p,q) > near) { continue }
            let faces: Vec<String> = cut.faces().iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|u| u.edge.index() == i))
                .map(|(k,f)| format!("{k} {} ({})",f.name,f.surface.kind())).collect();
            println!("  edge {i} {} v{}..v{} ({:.3e}, {:.3e} from it): {}",e.curve.kind(),e.v[0],e.v[1],distance(p0,q),distance(p1,q),faces.join("; "));
        }
    }
}

/// **Membership settles a hair outside where the tool passes close by** (#942 T1d-hypoid): a point
/// the hair (2e-5) off the hypoid's sweep beside a face family's wall, which the tooth passes at that
/// distance in a quadratic dip over the roll. Read by the trajectory's speed bound alone (85 where
/// the point moves at 30), the halving ran past `MOST_READS` and the trim refused its piece as
/// unsettled; read by the point's own speed at each stretch's middle and the acceleration bound, it
/// settles outside — and the point the hair inside, inside.
#[test]
fn membership_settles_a_hair_outside_where_the_tool_passes_close_by() {
    use cad_kernel::swept::member::{Solid,Swept};
    use cad_kernel::util::space::{add,scale};
    let (tooth,path) = hypoid_tooth();
    let solid = Solid::new(&tooth,0.01,1.).unwrap();
    let swept = Swept::new(&solid,&path,[-70f64.to_radians(),70f64.to_radians()]);
    let (p,n,hair) = ([29.639557235137353,10.128004301459285,15.22965729215133],[-0.16824040442306315,0.9388304834288936,-0.3004870874168042],
        1.9732398592686516e-05);
    assert!(matches!(swept.member(add(p,scale(n,-hair))),Ok(false)),"{:?}",swept.member(add(p,scale(n,-hair))));
    assert!(matches!(swept.member(add(p,scale(n,hair))),Ok(true)),"{:?}",swept.member(add(p,scale(n,hair))));
}

/// **The hypoid gear's tooth space cut by its pinion** (brep-bench `swept/hypoid-gear-cut-by-its-pinion`,
/// #942 T1d-hypoid): the tooth carried through the gear's blank by the two turns about skew axes, its
/// sweep built by the general road — its flanks' walls read only past their folds, each edge's fan
/// and its face's wall given their crossings, carried on to the corners they are born at — trimmed
/// within the blank's reach about the gear's axis, and cut from the blank: held to the volume and
/// area cadrs builds, within 7e-10 and 2e-9 (11792.246457828824 and 5510.2842692069335), at a
/// hundred-millionth. The trim within the reach is the only one (#1041): refused, the cut fell back
/// to the sweep whole and then to the closed solid, three arrangements for one.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 40 s: the hypoid's tooth space cut from its blank")]
fn the_hypoid_gears_tooth_space_is_cut_by_its_pinion() {
    let (tooth,path) = hypoid_tooth();
    let blank = hypoid_blank();
    let tol = tolerance_of(&blank);
    let roll = [-70f64.to_radians(),70f64.to_radians()];
    // (a refused trim is written where this names, and the road goes on to the whole's)
    let refused = std::env::temp_dir().join(format!("hypoid-trims-refused-{}",std::process::id()));
    let cut = cad_kernel::Context::from_vars(|k| (k == "SOLVENT_SWEEP_DUMP").then(|| refused.clone().into()))
        .run(|| cad_kernel::graph::cut_from(&blank,&tooth,&path,roll,0.01,tol)).unwrap_or_else(|u| panic!("{u:?}"));
    assert!(!refused.exists(),"a trim refused on the way to the cut, written to {}",refused.display());
    cut.check(tol).unwrap();
    let v = cad_kernel::props::volume(&cut);
    let a: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    assert!((v/11792.246457828824-1.).abs() <= 1e-8,"the cut blank's volume {v} against cadrs's 11792.246457828824");
    assert!((a/5510.2842692069335-1.).abs() <= 1e-8,"its surface {a} against cadrs's 5510.2842692069335");
    // The benchmark grades the exported solid. Exercise the same writer
    // and check that the cut survives import as a single closed shell.
    let text = cad_kernel::step::write(&cut,"hypoid",tolerance_of(&cut),cad_kernel::step::Fit::Exact).unwrap();
    let solids = cad_kernel::step_read::read(&text).unwrap();
    assert_eq!(solids.len(),1);
    let b = &solids[0].brep;
    b.check(tolerance_of(b)).unwrap();
    assert_eq!(b.shells().len(),1);
    assert!((cad_kernel::props::volume(b)/v-1.).abs() < 1e-8);
}

/// **A plane face sliding in its own plane at an instant is found there, its line read from the
/// twist's rate** (#1040, `general::sliding`): the straight bevel's tooth, whose toe and heel are
/// square to the pitch line, the relative motion's instantaneous axis as the tooth passes the middle
/// of its mesh — `n × ω` and `n · v₀` nought there, the whole cap's `n · v` nought — is found to slide
/// at `t = 0`, its two caps and no flank. Each cap's line there, read from the twist's first rate, is
/// the limit of its characteristic lines either side: it passes through the foot of O on the cap
/// (the motion spherical about O, the cap's second rate `F″ = ω′ · (n × y)` linear in the cap's
/// `y` from that foot), and the line a millionth of the roll past the instant lies along it, the way
/// it is read from after the instant. The hypoid's tooth, its pinion's axis 12 off the gear's, slides
/// nowhere; and a block turned about an axis square to its top, its top sliding in its plane all the
/// while, is refused by name.
#[test]
fn a_face_sliding_in_its_own_plane_is_found_at_its_instant() {
    use cad_kernel::util::space::{add,cross,distance,dot,norm,scale,sub};
    use cad_kernel::trajectory::Twist;
    let (tooth,path) = straight_bevel();
    let (g,_,_) = bevel_frame();
    let found = cad_kernel::swept::general::sliding(&tooth,&path,[-60f64.to_radians(),60f64.to_radians()]).unwrap_or_else(|u| panic!("{u:?}"));
    assert_eq!(found.len(),2,"{found:?}");
    for &(s0,f,[c,d]) in &found {
        assert!(s0.abs() <= 1e-15,"face {f} found sliding at {s0}");
        let face = &tooth.faces()[f];
        let cad_kernel::geom::Surface::Plane(frame) = &face.surface else { panic!("face {f} no plane") };
        let n = if face.reversed { scale(frame.z,-1.) } else { frame.z };
        assert!(norm(cross(n,g)) <= 1e-12,"face {f}, its normal {n:?}, is no cap");
        let foot = scale(n,dot(n,frame.o));
        let off = |p: [f64;3],c: [f64;3],d: [f64;3]| norm(cross(sub(p,c),d));
        assert!(off(foot,c,d) <= 1e-9,"face {f}'s line passes {:e} from the foot of O",off(foot,c,d));
        // (the characteristic line a millionth of the roll after the instant)
        let w = Twist::body(path.at(s0+1e-6).unwrap());
        let gg = cross(n,w.omega);
        let near = add(frame.o,scale(gg,(-dot(n,w.v0)-dot(frame.o,gg))/dot(gg,gg)));
        let way = scale(cross(n,gg),1./norm(gg));
        assert!(dot(way,d) > 0. && norm(cross(way,d)) <= 1e-5,"face {f}'s line turns from {d:?} to {way:?} past its slide");
        assert!(off(near,c,d) <= 1e-4 && distance(near,c) <= 1e-3,"face {f}'s line stands {:e} off the one past its slide",off(near,c,d));
    }
    let (tooth,path) = hypoid_tooth();
    let found = cad_kernel::swept::general::sliding(&tooth,&path,[-70f64.to_radians(),70f64.to_radians()]).unwrap_or_else(|u| panic!("{u:?}"));
    assert!(found.is_empty(),"the hypoid's tooth slides: {found:?}");
    let block = crate::brep::block([1.,1.,0.],[2.,2.,1.]);
    let turned = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.});
    match cad_kernel::swept::general::sliding(&block,&turned,[0.,1.]) {
        Err(cad_kernel::swept::closed::Unbuilt::Failed(why)) => assert!(why.msg.contains("slides in its own plane over"),"{why}"),
        other => panic!("a block turned about its top's normal: {other:?}"),
    }
}

/// **A dumped trim replayed in the suite's own build** (#1038): the directory `SOLVENT_SWEEP_DUMP`
/// was given (or its `reach`) named by `SOLVENT_REPLAY`, its trim run again under the test profile —
/// a refusal that turns on codegen is replayed where it was met, not by `sweep_probe`'s release build.
#[test]
#[ignore = "a tool: the trim dumped into $SOLVENT_REPLAY, replayed"]
fn a_dumped_trim_replayed() {
    let dir = std::env::var("SOLVENT_REPLAY").expect("SOLVENT_REPLAY names a dumped trim's directory");
    let t = cad_kernel::swept::dump::load_trim(std::path::Path::new(&dir)).unwrap();
    match cad_kernel::Context::from_vars(|k| std::env::var_os(k)).run(|| t.replay()) {
        Ok((b,report)) => println!("built: {} faces, volume {}; {report:?}",b.faces().len(),cad_kernel::props::volume(&b)),
        Err(why) => println!("refused: {why:?}"),
    }
}

/// The shell the straight bevel's sweep is wanted within: about O, the motion's fixed point, from
/// just within the blank's least distance from it (23.54, the cone distance of its front face) to
/// just past its greatest (34.07, its back face's corner on the bore).
fn bevel_shell() -> cad_kernel::swept::trim::Reach {
    cad_kernel::swept::trim::Reach::Shell {o:[0.;3],z:[0.,0.,1.],x:[-1.,0.,0.],inner:23.44,r:34.2}
}

/// **A face the shell about the motion's fixed point never holds bears no wall** (#1040,
/// `general::candidates_within`): the straight bevel's tooth turns about O, so each of its points
/// keeps its distance from O, and its toe (21.5 to 21.7 from O) and heel (35.5 and past), the caps
/// that slide in their own planes at `t = 0`, never enter the shell the blank lies in. Within it the
/// contact is read without them — no slide, no cap's wall, none of its edges' fans — and what is left
/// is the flanks' walls and the fans of the edges through O, every one a cone with apex O: the
/// line of each wall through each of its points passes through O (its rate across the lines,
/// `S_u`, along the point), to a millionth. The motion holds O still by its structure
/// (`Trajectory::fixed_point`), the hypoid's, its axes 12 apart, no point; and the shell itself is
/// the ball less the ball.
#[test]
fn a_face_the_shell_about_the_fixed_point_never_holds_bears_no_wall() {
    use cad_kernel::util::space::{cross,norm};
    let (tooth,path) = straight_bevel();
    let roll = [-60f64.to_radians(),60f64.to_radians()];
    let tol = tolerance_of(&hypoid_blank());
    let shell = bevel_shell();
    let (candidates,_,culled) = cad_kernel::swept::general::candidates_within(&tooth,&path,roll,tol,Some(cad_kernel::swept::general::Within::Shell {o:[0.;3],inner:23.44,r:34.2}))
        .unwrap_or_else(|u| panic!("{u:?}"));
    assert!(culled,"the caps read as within the shell");
    assert_eq!(path.fixed_point(),Some([0.;3]),"the bevel pair's motion holds O still");
    assert_eq!(hypoid_tooth().1.fixed_point(),None,"the hypoid's motion holds a point still");
    // (the walls, then the tool at either end of the roll, and no cap posed at its slide)
    let walls = &candidates[..candidates.len()-2];
    assert_eq!(walls.len(),7,"four edges' fans and three flanks' walls");
    for (k,c) in walls.iter().enumerate() {
        let located = cad_kernel::query::Located::new(c,tol);
        for (f,face) in c.faces().iter().enumerate() {
            if face.surface.defined::<cad_kernel::family::Sheet>().is_none() { panic!("candidate {k}'s face {f} is a {}",face.surface.kind()) };
            let [lo,hi] = located.parameter_box(f);
            for i in 0..=4 { for j in 0..=4 {
                let (p,su,_) = face.surface.d1([lo[0]+(hi[0]-lo[0])*i as f64/4.,lo[1]+(hi[1]-lo[1])*j as f64/4.]);
                let off = norm(cross(p,su))/(norm(p)*norm(su));
                assert!(off <= 1e-6,"candidate {k}'s face {f}: its line through {p:?} misses O by {off:e} of its length");
            } }
        }
    }
    let solid = shell.solid().unwrap();
    let v = cad_kernel::props::volume(&solid);
    let exact = 4./3.*std::f64::consts::PI*(34.2f64.powi(3)-23.44f64.powi(3));
    assert!((v/exact-1.).abs() <= 1e-9,"the shell's volume {v} against {exact}");
}

/// **The straight bevel gear's tooth space cut by its pinion** (brep-bench
/// `swept/straight-bevel-gear-cut-by-its-pinion`, #1040): the tooth carried through the blank by two
/// turns about axes meeting at O, its sweep built by the general road within the shell about O just
/// past the blank (`closed::shell_reach`) — its caps, which slide in their own planes as it passes
/// the middle of its mesh, never entering it — and cut from the blank: held to the volume and area
/// cadrs builds (11803.804464511666 and 5510.103282296842), within 2.2e-11 and 2.7e-11, at a
/// hundred-millionth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 100 s: the straight bevel's tooth space cut from its blank")]
fn the_straight_bevel_gears_tooth_space_is_cut_by_its_pinion() {
    let (tooth,path) = straight_bevel();
    let blank = hypoid_blank();
    let tol = tolerance_of(&blank);
    let roll = [-60f64.to_radians(),60f64.to_radians()];
    let cut = cad_kernel::graph::cut_from(&blank,&tooth,&path,roll,0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tol).unwrap();
    let v = cad_kernel::props::volume(&cut);
    let a: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    assert!((v/11803.804464511666-1.).abs() <= 1e-8,"the cut blank's volume {v} against cadrs's 11803.804464511666");
    assert!((a/5510.103282296842-1.).abs() <= 1e-8,"its surface {a} against cadrs's 5510.103282296842");
}


/// The full swept/tumbling-benchy motion, with a cube about the boat's
/// pivot. Check both directions of the envelope condition on vertices
/// against the original poses. The solver does not use this time grid.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier: full compound sweeps and a returning trim")]
fn cubes_on_benchys_cubic() {
    use cad_kernel::{block,space::sub,sweeps,tolerance,volume};
    use std::f64::consts::{TAU,PI,FRAC_PI_2};
    let pivot = [0.,0.,15.];
    let path = Trajectory::bezier_tumble(pivot,
        [pivot,[80.,0.,15.],[120.,80.,75.],[200.,80.,75.]],[TAU,PI,FRAC_PI_2]).unwrap();
    let poses = (0..=4096).map(|i| path.at(i as f64/4096.).unwrap().inverse()).collect::<Vec<_>>();
    for (h,reference) in [(4.,22629.887937),(5.,35575.028857),(6.,51543.044632)] {
        let cube = block([-h,-h,15.-h],[h,h,15.+h]).unwrap();
        let eps = tolerance(cube.size());
        let b = sweeps::sweep(&cube,&path,[0.,1.],eps).unwrap().built().unwrap();
        b.check(eps).unwrap();
        assert_eq!(b.shells().len(),1);
        assert!((volume(&b)-reference).abs() < 1e-6*reference);
        if h == 5. {
            // Independently intersect two moving cube edges at a
            // separation of .002. The cut must reach the vertex at
            // which the second contact meets the self-intersection.
            use cad_kernel::{EdgeCurve,space::distance};
            let at = |t,p| path.at(t).unwrap().point(p);
            let p = at(0.9724771393724551,[-5.,4.491440259241427,20.]);
            let q = at(0.9744771393724551,[-4.997658132536425,5.,20.]);
            assert!(distance(p,q) < eps);
            let exit = at(0.9779635369973456,[-5.,5.,20.]);
            assert!(b.edges().iter().any(|edge| {
                let EdgeCurve::Curve(c) = &edge.curve else { return false };
                let t = c.inverse(p);
                edge.t[0] <= t && t <= edge.t[1] && distance(c.point(t),p) < 4.*eps &&
                    edge.v.iter().any(|v| distance(b[*v].p,exit) < 4.*eps)
            }), "the two-time cut must join the fold at its exit");
        }
        for vertex in b.vertices() {
            let gap = poses.iter().map(|pose| sub(pose.point(vertex.p),pivot).into_iter()
                .map(f64::abs).fold(0.,f64::max)-h).fold(f64::INFINITY,f64::min);
            // A sampled time is within 1/8192 of the contact; a point
            // of either tool travels below 500 mm per unit parameter.
            assert!((-1e-5..=500./8192.).contains(&gap),"{h} {:?} {gap}",vertex.p);
        }
    }
}

/// The four-armed star of #585 (arms 8 wide out to 30, 10 thick), the blank it cuts and its motion:
/// turning about `z`, seen from the blank turning at −4/6 of it about an axis 0.1 rad off `z` 50 away.
fn tilted_star(arms: usize) -> (cad_kernel::topo::Brep,cad_kernel::topo::Brep,Trajectory) {
    // (all four arms, or the one towards the blank alone)
    let mut p: Vec<[f64;3]> = if arms == 1 { vec![[4.,-4.,-10.],[4.,4.,-10.],[-30.,4.,-10.],[-30.,-4.,-10.]] } else { Vec::new() };
    for (s,c) in [(0.,1.),(1.,0.),(0.,-1.),(-1.,0.)].into_iter().filter(|_| arms == 4) {
        p.extend([[4.,-4.],[30.,-4.],[30.,4.]].map(|[x,y]: [f64;2]| [x*c-y*s,x*s+y*c,-10.]));
    }
    let profile = cad_kernel::build::Profile {origin:p[0],normal:[0.,0.,1.],loops:vec![crate::brep::poly(&p)],names:vec![]};
    let tool = cad_kernel::build::prism(&profile,0.,10.).unwrap();
    let (sn,cs) = 0.1f64.sin_cos();
    let (axis,at) = ([0.,sn,cs],[-50.,0.,-5.]);
    let blank = cad_kernel::build::cone([at[0]-3.*axis[0],at[1]-3.*axis[1],at[2]-3.*axis[2]],axis,40.,40.,6.).unwrap();
    let path = Trajectory::Relative {
        source:Box::new(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.})),
        observer:Box::new(Trajectory::Twist(Screw {origin:at,axis,ratio:-4./6.,advance:0.})),
    };
    (tool,blank,path)
}

/// **A tilted star's cut over a sixth of a turn is built** (#1039, #585): an edge's fan and the wall of
/// a face of it cross from the corner the face's fold passes the edge at, 7.8° into the roll, where the
/// traced branch was three overlapping pieces, none reaching the corner, and the trim refused ("the
/// boundary is open along a rail edge"). Held to membership (`star_held`).
#[test]
fn a_tilted_stars_part_roll_is_cut_where_its_fold_passes_an_edge() { star_held(60.); }

/// **A tilted star's cut over its whole period closes on itself** (#585): over 540° the blank turns
/// once back and the star stands where it began, seen from it, so the sweep has no ends. Held to
/// membership (`star_held`), and to a volume counted apart from the kernel, 17432.7 ± 0.9: points
/// against poses 0.16°, 0.04° and 0.01° apart, carried to a step of nought.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes")]
fn a_tilted_stars_whole_period_is_cut_and_closes_on_itself() {
    let v = star_held(540.);
    assert!((v-17432.8094).abs() < 1e-6*v,"{v}");
}

/// The volume left of the tilted star's blank cut over `[0, turn]` degrees, held to membership: at
/// 24³ places through the blank's box, a point in the blank stands in what is left just where no pose
/// of the tool holds it, those a pose comes within 5e-3 of apart, no pose read standing nearer a point
/// than that.
fn star_held(turn: f64) -> f64 {
    use cad_kernel::swept::member::Solid;
    let (star,blank,path) = tilted_star(4);
    let roll = [0.,turn.to_radians()];
    let tol = tolerance_of(&blank);
    let cut = cad_kernel::sweeps::cut_from(&blank,&star,&path,roll,0.01,tol).unwrap();
    cut.check(tol).unwrap();
    // (the star as its plane distances: within an arm's box, its nearest side, in every pose)
    let count = (turn/60.*40_000.) as usize;
    let poses: Vec<_> = (0..=count).map(|k| path.pose(roll[0]+(roll[1]-roll[0])*k as f64/count as f64).unwrap()).collect();
    let depth = |p: [f64;3]| poses.iter().map(|q| {
        let d = cad_kernel::util::space::sub(p,q.p);
        let y: [f64;3] = std::array::from_fn(|k| (0..3).map(|i| q.r[i][k]*d[i]).sum());
        let (x,w,z) = (y[0].abs().max(y[1].abs()),y[0].abs().min(y[1].abs()),5.-(y[2]+5.).abs());
        z.min(30.-x).min(4.-w)
    }).fold(f64::NEG_INFINITY,f64::max);
    let (left,whole) = (Solid::new(&cut,0.002,1.).unwrap(),Solid::new(&blank,0.002,1.).unwrap());
    let (lo,hi) = blank.bounds();
    let (mut read,mut removed) = (0,0);
    for i in 0..24usize.pow(3) {
        let p: [f64;3] = std::array::from_fn(|k| lo[k]+(hi[k]-lo[k])*((i/24usize.pow(k as u32))%24) as f64/23.*0.998+0.001*(hi[k]-lo[k]));
        if p[0] < -32. || whole.signed_distance(p) > -5e-3 { continue }
        let d = depth(p);
        if d.abs() < 5e-3 { continue }
        read += 1;
        if d > 0. { removed += 1 }
        assert_eq!(left.signed_distance(p) > 0.,d > 0.,"{p:?}, {d:e} within the nearest pose");
    }
    assert!(read > 500 && removed > 100,"{read} places read, {removed} of them cut away");
    cad_kernel::props::volume(&cut)
}

/// **The crossing born at a corner is told only where the corner's rates tell it** (#1039): `F‴` is
/// what parts the crossing from the path, and where it is nought with `F′` and `F″` the sweep is
/// refused by name. The one point `x` of one turn seen from another a radian off it with all three nought at an instant for a
/// face square to `y` — its height `d` at the pose `t` affine in `x`, each rate of it a difference of
/// the eighth order — made a point of a block's top edge.
#[test]
fn a_corner_whose_rates_do_not_tell_its_crossing_is_refused_by_name() {
    let now = 0.8;
    let (sn,cs) = 1f64.sin_cos();
    let path = Trajectory::Relative {
        source:Box::new(Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.})),
        observer:Box::new(Trajectory::Twist(Screw {origin:[-5.,0.,-1.],axis:[0.,sn,cs],ratio:-4./6.,advance:0.})),
    };
    // the height over the tool's `x` of the world's point it stands at now, `t` later
    let start = path.pose(now).unwrap();
    let height = |x: [f64;3],t: f64| {
        let q = path.pose(now+t).unwrap();
        let w: [f64;3] = std::array::from_fn(|i| (0..3).map(|k| start.r[i][k]*x[k]).sum::<f64>()+start.p[i]-q.p[i]);
        (0..3).map(|i| q.r[i][1]*w[i]).sum::<f64>()
    };
    // its first, second and third rates at nought, to the eighth order
    let rates = |x: [f64;3]| -> [f64;3] {
        const H: f64 = 0.04;
        let at = |k: i32| height(x,k as f64*H);
        let (odd,even) = (|k: i32| at(k)-at(-k),|k: i32| at(k)+at(-k));
        [(odd(1)*4./5.-odd(2)/5.+odd(3)*4./105.-odd(4)/280.)/H,
         (at(0)*-205./72.+even(1)*8./5.-even(2)/5.+even(3)*8./315.-even(4)/560.)/(H*H),
         (odd(1)*-1669./720.+odd(2)*4369./2520.-odd(3)*541./1120.+odd(4)*1261./15120.-odd(5)*41./6048.)/(H*H*H)]
    };
    let c = rates([0.;3]);
    let mut m = [0.;9];
    for k in 0..3 {
        let mut e = [0.;3];
        e[k] = 1.;
        let r = rates(e);
        for i in 0..3 { m[3*i+k] = r[i]-c[i] }
    }
    let mut x = c.map(|v| -v);
    assert!(cad_kernel::util::linalg::lu_solve(3,&mut m,&mut x));
    assert!(rates(x).iter().all(|r| r.abs() < 1e-8),"{:?}",rates(x));
    let mut said = Vec::new();
    for (up,out) in [(1.,1.),(1.,-1.),(-1.,1.),(-1.,-1.)] {
        // (the point a third along the edge, the block below or above it and to either side)
        let far = [x[0]+0.6,x[1]-0.8*out,x[2]-0.7*up];
        let (a,b) = ([x[0]-0.3,x[1].min(far[1]),x[2].min(far[2])],[far[0],x[1].max(far[1]),x[2].max(far[2])]);
        let block = crate::brep::block(a,b);
        match cad_kernel::swept::general::candidates(&block,&path,[now-0.05,now+0.05],cad_kernel::geom::tolerance(block.size())) {
            Ok(_) => said.push("built".to_string()),
            Err(e) => said.push(format!("{e:?}")),
        }
    }
    assert!(said.iter().all(|s| s.contains("is not told by its rates there")),"{said:#?}");
}

/// **One arm of the tilted star is cut, its edges beside a corner merged and measured as they are read**
/// (#587, `Editor::measure_merged`): the fan's rail, the wall's end rim and their crossing leave the
/// corner tangent to one another and are one edge as far as they stand together, 1.6100163e-7 apart at
/// its end; the face's pcurve there, ending at the vertex's foot, stood 3.4e-13 farther off, past the
/// edge's tolerance, and the solid was refused. Counted at four million points against
/// poses 0.01° apart, apart from the kernel: 28477.45 ± 1.18.
#[test]
fn one_arm_of_a_tilted_star_is_cut_its_merged_edges_measured() {
    let (arm,blank,path) = tilted_star(1);
    let tol = tolerance_of(&blank);
    let cut = cad_kernel::sweeps::cut_from(&blank,&arm,&path,[-20f64.to_radians(),20f64.to_radians()],0.01,tol).unwrap();
    cut.check(tol).unwrap();
    let v = cad_kernel::props::volume(&cut);
    assert!((v-28476.687562).abs() < 1e-7*v,"{v}");
}

/// **A branch carried along a meeting two walls barely cross at stands on it** (`carried`): a plane
/// sinking `10⁻¹⁰` of the way along a cylinder's crest line meets it in the parabola `x² = 2·10⁻¹⁰ y`,
/// the two at a sine of 1e-5 there. The pair of one step is within the tolerance of both walls at
/// the next still, thousands of tolerances off their meeting: taken so, the branch was a stair, and
/// in a tumbling prism no halving ended it, 94 million points whose index asked for 38 GB and stopped
/// the slow tier's kernel run.
#[test]
fn a_branch_carried_where_two_walls_barely_cross_is_their_meeting() {
    use cad_kernel::geom::{Curve,Frame,Surface};
    let (sink,tol) = (1e-10_f64,2e-9);
    let crest = Surface::Cylinder(Frame::about([0.;3],[0.,1.,0.]),1.);
    let plane = Surface::Plane(Frame::about([0.,0.,1.],[0.,sink,1.]));
    // (the meeting: `z = 1 − sink y`, `x² = 1 − z²`)
    let on = |y: f64| [(sink*y*(2.-sink*y)).sqrt(),y,1.-sink*y];
    let c = cad_kernel::swept::general::carried_between([&crest,&plane],on(1.),on(2.),tol).expect("carried");
    let Curve::BSpline(b) = &c else { panic!("a polyline") };
    assert!(b.poles.len() < 200,"{} points",b.poles.len());
    let [t0,t1] = cad_kernel::geom::curve_domain(&c).unwrap();
    for k in 0..=1000 {
        let p = c.point(t0+(t1-t0)*k as f64/1000.);
        let off = (p[0]-on(p[1])[0]).abs();
        assert!(off < tol,"{off:e} off the meeting at {p:?}, of {} points",b.poles.len());
    }
}
