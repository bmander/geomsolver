//! **The contact's road under any motion** (`brep::swept::general`, #880 T1d): a tool carried by a
//! motion no constant twist takes, its candidates edges whose numbers move with the roll — each
//! sharp edge's fan, each plane face's characteristic line — and the tool at either end, trimmed by
//! membership and judged. The contact itself is read exactly: its shape changes only where the
//! instants say, and each piece's ends stand where the faces' `n · v` say.
use gcs_core::brep::trajectory::{Screw,Trajectory};

/// brep-bench's `swept/tumbling-cube`'s motion: turned by `t/4` about the vertical line through
/// `(2, 0, 0)`, seen from a frame turning by `t` about the line through `(0, 0.5, 0.5)` along `x`.
fn tumble() -> Trajectory {
    let own = Trajectory::Twist(Screw {origin:[2.,0.,0.],axis:[0.,0.,1.],ratio:0.25,advance:0.});
    let frame = Trajectory::Twist(Screw {origin:[0.,0.5,0.5],axis:[1.,0.,0.],ratio:1.,advance:0.});
    Trajectory::Relative {source:Box::new(own),observer:Box::new(frame)}
}

/// The cube of edge 1.2 about `(3, 0, 2)`.
fn cube() -> gcs_core::brep::topo::Brep { crate::brep::block([2.4,-0.6,1.4],[3.6,0.6,2.6]) }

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
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let path = tumble();
    let built = gcs_core::brep::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    let v = gcs_core::brep::props::volume(&built);
    // (to a ten-millionth: where each foot settles beside the pinch moves it by that much)
    assert!((v-3.473927661217455).abs() <= 1e-7*v,"{v}");
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// **A cube tumbling two degrees either way is built by the general road through `closed`** (#880
/// T1d): no convex solid of revolution, so K2 refused it (`Curved` at its corner) before reading
/// anything; `closed` now asks the general road, its candidates trimmed by membership and judged, and
/// the solid is held to membership at points through its box. (Turned farther, the bench's 75°, its
/// face x = 3.6 moving all but in its own plane, the trim's meetings near where three of its sheets
/// meet do not yet join.)
#[test]
fn a_cube_tumbling_two_degrees_is_built_by_the_general_road() {
    let cube = cube();
    let roll = [-2f64.to_radians(),2f64.to_radians()];
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let path = tumble();
    let built = gcs_core::brep::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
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
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let path = tumble();
    let built = gcs_core::brep::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    crate::swept_closed::agrees_over(&built,&cube,&path,roll);
}

/// What the general road gives the trim for the cube tumbling `deg` either way, as `closed` gives
/// it: the tool, the motion, the roll, the candidates, their given meetings, and how the trim reads.
fn cube_trimming(deg: f64) -> gcs_core::brep::swept::dump::Trimming {
    let tool = cube();
    let roll = [-deg.to_radians(),deg.to_radians()];
    let tol = gcs_core::brep::geom::tolerance(tool.size());
    let path = tumble();
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tool,&path,roll,tol).unwrap();
    let size = tool.size();
    let trim = gcs_core::brep::swept::trim::Trim {resolution:size/32.,hair:(4.*tol).max(1e-6*size),reach:None};
    gcs_core::brep::swept::dump::Trimming {bar:tool.size(),tool,path,roll,candidates,given,tol,trim}
}

/// What a trim gives (#942 F5): its solid's faces, volume to the bit and report, or its refusal.
fn outcome(trimming: &gcs_core::brep::swept::dump::Trimming) -> String {
    match trimming.replay() {
        Ok((b,report)) => format!("built: {} faces, volume {:e}, {report:?}",b.faces.len(),gcs_core::brep::props::volume(&b)),
        Err(why) => format!("{why:?}"),
    }
}

/// What a trim replayed from its dump gives (#942 F5): what `trim.replay()` gave, then the same
/// trim written (`dump_trim`), read back (`load_trim`) and replayed giving it alike.
fn replayed_alike(trimming: &gcs_core::brep::swept::dump::Trimming,name: &str) -> String {
    use gcs_core::brep::swept::dump::{dump_trim,load_trim};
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

/// **The general road's candidates are written whole** (#942 F5): its walls (`Surface::Family`),
/// the rails and rims along them, and the meetings it gives — each written, read back and written
/// again to the same text, so a trim of them is run again bit for bit apart from the road.
#[test]
fn the_general_roads_candidates_are_written_and_read_back_whole() {
    use gcs_core::brep::swept::dump::{dump_trim,load_trim,read,write};
    let t = cube_trimming(2.);
    let kinds: std::collections::BTreeSet<&str> = t.candidates.iter().flat_map(|c| c.faces.iter().map(|f| f.surface.kind())).collect();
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
    assert_eq!(gcs_core::brep::props::volume(&built),gcs_core::brep::props::volume(&direct));
    // (and its questions answer from the files: the boundary up through the top lies on a candidate
    // within the tolerance, and a given rail's own point is found on that rail)
    let crossings = loaded.boundary_along([3.,0.,2.6],[0.,0.,1.],0.3,200).unwrap();
    assert_eq!(crossings.len(),1,"{crossings:?}");
    assert_eq!((crossings[0].from,crossings[0].to),(Some(true),Some(false)));
    assert!(crossings[0].on.first().is_some_and(|n| n.off.abs() <= loaded.tol),"{crossings:?}");
    let rail = loaded.given.iter().flat_map(|g| &g.curves).find(|c| c.kind() == "rail").expect("a rail given");
    let d = gcs_core::brep::query::curve_domain(rail).unwrap();
    let at = rail.point(0.5*(d[0]+d[1]));
    let near = loaded.through(at,1e-9);
    assert!(near.given.iter().any(|g| g.2 == "rail" && g.3 <= 1e-9),"{:?}",near.given);
    assert!(near.faces.len() >= 2,"a rail stands on both its walls: {:?}",near.faces);
}

/// **A refused trim replays from its dump to the same refusal** (#942 F5's gate, fast): the cube
/// tumbling 13° either way, refused in its trim, gives the same refusal run again from the files —
/// every wall written with the number it is shared by, so the walls read back are shared as they
/// were built (a wall's inverse starts from its last foot: read back apart, the refusal's points
/// moved in their last digits). The 15° cube replayed its refusal here until #942 T1d-cube built
/// it, the 10° cube until #1034 did (two meetings crossing at a shallow angle polished onto their
/// crossing, `meeting::crossings`), and the 12° cube until the general road's sweep was cut in a
/// third of the time (#1037: refused since by a point its judge reads wrong); the bench's 75° cube,
/// below, replays one with a fan cut into runs.
#[test]
fn a_refused_trim_replays_from_its_dump_to_the_same_refusal() {
    let why = replayed_alike(&cube_trimming(13.),"cube-13-dump");
    assert!(why.contains("a meeting the trim was not given"),"{why}");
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
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let path = tumble();
    let built = gcs_core::brep::swept::closed::closed(&cube,&path,roll,cube.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    built.check(tol).unwrap();
    let v = gcs_core::brep::props::volume(&built);
    // (to a ten-millionth: where each foot settles beside the pinches moves it by that much. The
    // reading's own: an inverse pcurve beside a fold read so that its foot stays on the edge, #942
    // `topo`, moved it from 11.0993123 by 7.7e-6, the faces and edges alike — the mesh's volume at
    // sags of 1e-5, 3e-6 and 1e-6 reads 11.0993002, 11.0993144 and 11.0993176, its error falling
    // with the sag toward 11.099319, and cadrs reads 11.0993194: the earlier reading was off)
    assert!((v-11.099319755384721).abs() <= 1e-7*v,"{v}");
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
    let (v,w) = (gcs_core::brep::props::volume(&built),gcs_core::brep::props::volume(&completed));
    assert!((v-w).abs() <= 1e-9*v.abs(),"completed, the trim builds {w}, the whole given {v}");
}

/// A rise of `6s + 0.3s²` after `s` turns (brep-bench's `swept/square-thread-at-a-growing-lead`):
/// a lead growing from 6 by 0.6 a turn.
#[derive(Debug)]
struct Rise;

impl Rise { fn of(s: f64) -> f64 { 6.*s+0.3*s*s } }

impl gcs_core::brep::trajectory::Pace for Rise {
    fn jet(&self,theta: f64) -> Result<[f64;2],gcs_core::brep::KernelError> {
        let s = theta/std::f64::consts::TAU;
        Ok([Rise::of(s),(6.+0.6*s)/std::f64::consts::TAU])
    }
    fn range(&self,[a,b]: [f64;2]) -> Result<[f64;2],gcs_core::brep::KernelError> {
        let (s0,s1) = (a.min(b)/std::f64::consts::TAU,a.max(b)/std::f64::consts::TAU);
        let mut vs = vec![Rise::of(s0),Rise::of(s1)];
        if s0 < -10. && -10. < s1 { vs.push(Rise::of(-10.)) }
        Ok([vs.iter().cloned().fold(f64::INFINITY,f64::min),vs.iter().cloned().fold(f64::NEG_INFINITY,f64::max)])
    }
    fn enclose(&self,roll: gcs_core::brep::util::interval::Interval)
        -> Result<[gcs_core::brep::util::interval::Interval;2],gcs_core::brep::util::interval::Error> {
        use gcs_core::brep::util::interval::{Error,Interval};
        let [a,b] = roll.bounds();
        let [lo,hi] = self.range([a,b]).map_err(|_| Error::InvalidBounds)?;
        let rate = |t: f64| (6.+0.6*t/std::f64::consts::TAU)/std::f64::consts::TAU;
        let wide = |lo: f64,hi: f64| Interval::new(lo-lo.abs()*1e-15-1e-300,hi+hi.abs()*1e-15+1e-300);
        Ok([wide(lo,hi)?,wide(rate(a).min(rate(b)),rate(a).max(rate(b)))?])
    }
}

/// The bar `4 ≤ x ≤ 12, −8 ≤ y ≤ 8, −1 ≤ z ≤ 1` turned about `z` and risen at `Rise`'s pace, seen from
/// a spindle turning back under it (brep-bench's thread at a growing lead).
fn growing_lead() -> (gcs_core::brep::topo::Brep,Trajectory) {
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
    let tol = gcs_core::brep::geom::tolerance(bar.size());
    let built = gcs_core::brep::swept::closed::closed(&bar,&path,roll,bar.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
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
    let rod = gcs_core::brep::build::prism(&gcs_core::brep::build::disc([0.;3],up,5.),0.,20.).unwrap();
    let roll = [-90f64.to_radians(),1260f64.to_radians()];
    let tol = gcs_core::brep::geom::tolerance(rod.size().max(bar.size()));
    let cut = gcs_core::brep::swept::closed::cut_from(&rod,&bar,&path,roll,bar.size(),tol).unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tolerance_of(&cut)).unwrap();
    let v = gcs_core::brep::props::volume(&cut);
    let a: f64 = cut.faces.iter().map(|f| gcs_core::brep::props::area(&cut,f)).sum();
    assert!((v/1324.478271075-1.).abs() <= 1e-9,"the threaded rod's volume {v} against 1324.478271075");
    assert!((a/808.437626175-1.).abs() <= 1e-9,"its surface {a} against 808.437626175");
}

fn tolerance_of(b: &gcs_core::brep::topo::Brep) -> f64 { gcs_core::brep::geom::tolerance(b.size()) }

/// **The paths the general road gives lie on both their walls**: each given rail — a vertex's path
/// two fans share, the path where a face's chord reaches an edge of it, over each stretch holding
/// that end — within a millionth of the cube of both surfaces it is given for, read at seventeen
/// points along it. (Not yet held: a wall's meeting with the cube at an end of the roll, marched in
/// the wall's parameters, stands 1.1e-3 off the wall near a corner of the cube there.)
#[test]
fn the_paths_the_general_road_gives_lie_on_both_their_walls() {
    let cube = cube();
    let roll = [-15f64.to_radians(),15f64.to_radians()];
    let tol = gcs_core::brep::geom::tolerance(cube.size());
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&cube,&tumble(),roll,tol).unwrap();
    assert!(candidates.len() > 2 && !given.is_empty(),"{} candidates, {} given",candidates.len(),given.len());
    let mut read = 0;
    for g in &given { for c in g.curves.iter().filter(|c| matches!(c,gcs_core::brep::geom::Curve::Rail(..))) {
        let [lo,hi] = gcs_core::brep::query::curve_domain(c).unwrap();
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
fn bevel_tooth() -> gcs_core::brep::topo::Brep {
    use gcs_core::brep::build::{kept,prism};
    use gcs_core::space::{add,cross,dot,scale,unit};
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
fn straight_bevel() -> (gcs_core::brep::topo::Brep,Trajectory) {
    let pinion = Trajectory::Twist(Screw {origin:[0.;3],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:-0.5,advance:0.});
    (bevel_tooth(),Trajectory::Relative {source:Box::new(pinion),observer:Box::new(gear)})
}

/// brep-bench's hypoid gear cut by its pinion (`swept/hypoid-gear-cut-by-its-pinion`): the straight
/// bevel case's tooth (`bevel_tooth`) turned about the gear's axis by `φ`
/// (`sin φ = 24/(75 − 5√5)`); and the motion that carries it, the pinion turning about the line
/// through `(0, 12, 0)` along `x` seen from the gear turning `−7/15` as fast about `z`.
fn hypoid_tooth() -> (gcs_core::brep::topo::Brep,Trajectory) {
    let phi = (24./(75.-5.*5f64.sqrt())).asin();
    let tooth = bevel_tooth().moved(&gcs_core::brep::geom::Rigid::turn([0.;3],[0.,0.,1.],phi));
    let pinion = Trajectory::Twist(Screw {origin:[0.,12.,0.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:-7./15.,advance:0.});
    (tooth,Trajectory::Relative {source:Box::new(pinion),observer:Box::new(gear)})
}

/// The bevel gear's blank the hypoid's tooth is cut from: the quadrilateral of the points `s g + u d`
/// in the xz-plane turned about `z`.
fn hypoid_blank() -> gcs_core::brep::topo::Brep {
    use gcs_core::space::{add,scale};
    let (g,d,ae) = bevel_frame();
    let ai = ae-10.;
    let at = |s: f64,u: f64| add(scale(g,s),scale(d,u));
    gcs_core::brep::build::revolve(&crate::swept_rings::polygon(&[at(ae,-2.),at(ae,6.),at(ai,6.),at(ai,-2.*ai/ae)]),[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap()
}

/// **A flank's wall is read only past its fold, and an edge's fan and its face's wall are given
/// their crossing** (#942 T1d-hypoid): over the stretch of the hypoid's roll where the fold of the
/// tooth's flank enters it through its toe edge, every face family's wall holds no fold within its
/// faces — its sheet's normal `S_u × S_s` keeps one side of the face's middle's over a grid of each
/// face's parameters (read whole, past its fold, the wall doubled back over itself and a meeting
/// traced on it ran 3.8e-2 off both walls) — and some crossing beside a path is given, each lying on
/// both its walls to what a patch is read to, a thousand tolerances (traced on past where a wall
/// ends, over its sheet carried on, one ran 1.5e-2 off it at the roll's end). How near the
/// crossings lie, and the corners they are carried on to, the gear's cut holds against cadrs's
/// (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`).
#[test]
fn a_flanks_wall_is_read_only_past_its_fold_and_its_crossing_is_given() {
    use gcs_core::space::{cross,dot,distance};
    let (tooth,path) = hypoid_tooth();
    let roll = [-23f64.to_radians(),-18f64.to_radians()];
    let tol = tolerance_of(&hypoid_blank());
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    for (k,c) in candidates.iter().enumerate() {
        let located = gcs_core::brep::query::Located::new(c,tol);
        for (f,face) in c.faces.iter().enumerate() {
            let gcs_core::brep::geom::Surface::Family(..) = &face.surface else { continue };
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
    for g in &given { for c in g.curves.iter().filter(|c| matches!(c,gcs_core::brep::geom::Curve::BSpline(..))) {
        let [lo,hi] = gcs_core::brep::query::curve_domain(c).unwrap();
        for k in 0..=64 {
            let p = c.point(lo+(hi-lo)*k as f64/64.);
            for s in &g.surfaces {
                let off = distance(s.point(s.inverse(p)),p);
                assert!(off <= 1.01e3*tol,"a crossing given {off:e} off a {}, at {p:?} ({k} of 64)",s.kind());
            }
        }
        crossings += 1;
    } }
    assert!(crossings > 0,"no crossing given beside a path");
}

/// **Membership settles a hair outside where the tool passes close by** (#942 T1d-hypoid): a point
/// the hair (2e-5) off the hypoid's sweep beside a face family's wall, which the tooth passes at that
/// distance in a quadratic dip over the roll. Read by the trajectory's speed bound alone (85 where
/// the point moves at 30), the halving ran past `MOST_READS` and the trim refused its piece as
/// unsettled; read by the point's own speed at each stretch's middle and the acceleration bound, it
/// settles outside — and the point the hair inside, inside.
#[test]
fn membership_settles_a_hair_outside_where_the_tool_passes_close_by() {
    use gcs_core::brep::swept::member::{Solid,Swept};
    use gcs_core::space::{add,scale};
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
/// hundred-millionth.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 70 s: the hypoid's tooth space cut from its blank")]
fn the_hypoid_gears_tooth_space_is_cut_by_its_pinion() {
    let (tooth,path) = hypoid_tooth();
    let blank = hypoid_blank();
    let tol = tolerance_of(&blank);
    let roll = [-70f64.to_radians(),70f64.to_radians()];
    let cut = gcs_core::brep::swept::closed::cut_from(&blank,&tooth,&path,roll,0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tol).unwrap();
    let v = gcs_core::brep::props::volume(&cut);
    let a: f64 = cut.faces.iter().map(|f| gcs_core::brep::props::area(&cut,f)).sum();
    assert!((v/11792.246457828824-1.).abs() <= 1e-8,"the cut blank's volume {v} against cadrs's 11792.246457828824");
    assert!((a/5510.2842692069335-1.).abs() <= 1e-8,"its surface {a} against cadrs's 5510.2842692069335");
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
    use gcs_core::space::{add,cross,distance,dot,norm,scale,sub};
    use gcs_core::brep::trajectory::Twist;
    let (tooth,path) = straight_bevel();
    let (g,_,_) = bevel_frame();
    let found = gcs_core::brep::swept::general::sliding(&tooth,&path,[-60f64.to_radians(),60f64.to_radians()]).unwrap_or_else(|u| panic!("{u:?}"));
    assert_eq!(found.len(),2,"{found:?}");
    for &(s0,f,[c,d]) in &found {
        assert!(s0.abs() <= 1e-15,"face {f} found sliding at {s0}");
        let face = &tooth.faces[f];
        let gcs_core::brep::geom::Surface::Plane(frame) = &face.surface else { panic!("face {f} no plane") };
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
    let found = gcs_core::brep::swept::general::sliding(&tooth,&path,[-70f64.to_radians(),70f64.to_radians()]).unwrap_or_else(|u| panic!("{u:?}"));
    assert!(found.is_empty(),"the hypoid's tooth slides: {found:?}");
    let block = crate::brep::block([1.,1.,0.],[2.,2.,1.]);
    let turned = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1.,advance:0.});
    match gcs_core::brep::swept::general::sliding(&block,&turned,[0.,1.]) {
        Err(gcs_core::brep::swept::closed::Unbuilt::Failed(why)) => assert!(why.contains("slides in its own plane over"),"{why}"),
        other => panic!("a block turned about its top's normal: {other:?}"),
    }
}

/// The shell the straight bevel's sweep is wanted within: about O, the motion's fixed point, from
/// just within the blank's least distance from it (23.54, the cone distance of its front face) to
/// just past its greatest (34.07, its back face's corner on the bore).
fn bevel_shell() -> gcs_core::brep::swept::trim::Reach {
    gcs_core::brep::swept::trim::Reach::Shell {o:[0.;3],z:[0.,0.,1.],x:[-1.,0.,0.],inner:23.44,r:34.2}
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
    use gcs_core::space::{cross,norm};
    let (tooth,path) = straight_bevel();
    let roll = [-60f64.to_radians(),60f64.to_radians()];
    let tol = tolerance_of(&hypoid_blank());
    let shell = bevel_shell();
    let (candidates,_,culled) = gcs_core::brep::swept::general::candidates_within(&tooth,&path,roll,tol,Some(([0.;3],[23.44,34.2])))
        .unwrap_or_else(|u| panic!("{u:?}"));
    assert!(culled,"the caps read as within the shell");
    assert_eq!(path.fixed_point(),Some([0.;3]),"the bevel pair's motion holds O still");
    assert_eq!(hypoid_tooth().1.fixed_point(),None,"the hypoid's motion holds a point still");
    // (the walls, then the tool at either end of the roll, and no cap posed at its slide)
    let walls = &candidates[..candidates.len()-2];
    assert_eq!(walls.len(),7,"four edges' fans and three flanks' walls");
    for (k,c) in walls.iter().enumerate() {
        let located = gcs_core::brep::query::Located::new(c,tol);
        for (f,face) in c.faces.iter().enumerate() {
            let gcs_core::brep::geom::Surface::Family(..) = &face.surface else { panic!("candidate {k}'s face {f} is a {}",face.surface.kind()) };
            let [lo,hi] = located.parameter_box(f);
            for i in 0..=4 { for j in 0..=4 {
                let (p,su,_) = face.surface.d1([lo[0]+(hi[0]-lo[0])*i as f64/4.,lo[1]+(hi[1]-lo[1])*j as f64/4.]);
                let off = norm(cross(p,su))/(norm(p)*norm(su));
                assert!(off <= 1e-6,"candidate {k}'s face {f}: its line through {p:?} misses O by {off:e} of its length");
            } }
        }
    }
    let solid = shell.solid().unwrap();
    let v = gcs_core::brep::props::volume(&solid);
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
    let cut = gcs_core::brep::swept::closed::cut_from(&blank,&tooth,&path,roll,0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tol).unwrap();
    let v = gcs_core::brep::props::volume(&cut);
    let a: f64 = cut.faces.iter().map(|f| gcs_core::brep::props::area(&cut,f)).sum();
    assert!((v/11803.804464511666-1.).abs() <= 1e-8,"the cut blank's volume {v} against cadrs's 11803.804464511666");
    assert!((a/5510.103282296842-1.).abs() <= 1e-8,"its surface {a} against cadrs's 5510.103282296842");
}
