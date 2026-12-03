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

/// One reading of a crossing given beside a path (#1038): how far it stands along the curve from
/// the end nearer the corner it is born at (`from`, chord by chord); for each wall, how far off it
/// stands by a foot walked along the curve (`off`) and by the wall's own `inverse` (`inverse`), the
/// sine of the wall's two rates at the walked foot (`fold`: its area factor, nought on its fold),
/// and how far its foot stands out of the wall's faces (`out`: past their nearest edge, or less how
/// far within it); and how far off the meeting `a(u, s) = b(u′, s′)` solved in the plane square to
/// the curve there (`meeting`, none where Newton does not settle), and how far that meeting's point
/// stands out of each wall's faces (`truth`: where the crossing the curve stands for lies). With
/// each wall's walked foot `(u, s)` and the edge of its faces nearest it.
#[derive(Debug,Clone,Copy)]
struct Read { from: f64,foot: [[f64;2];2],edge: [Option<u32>;2],off: [f64;2],inverse: [f64;2],fold: [f64;2],out: [Option<f64>;2],meeting: Option<f64>,truth: [Option<f64>;2] }

/// **A crossing read against its two walls where a wall's own inverse may not be trusted** (#1038):
/// at `n` places spread evenly along `c` and `n` more crowded geometrically into each end (to a
/// ten-millionth of its parameters), read from the end farther from `corner` to the nearer, each
/// wall's foot found by Newton (`Surface::foot_from`) from the foot before — the first from a grid
/// over the parameters of the wall's faces, held to them — so beside a wall's fold, where the
/// global inverse may settle on its other layer (and reads from the last foot it found), the foot
/// stays on the sheet of the faces the curve parts. Out of a wall's
/// faces is read at that foot against the faces of `cands[i]` (the candidate wall `i` is a face of)
/// on that surface: in none of them (`Located::face_place`), the distance to their nearest edge.
/// The meeting is solved from the two feet, its fourth equation the plane square to the curve
/// through the point.
fn read_crossing(c: &gcs_core::brep::geom::Curve,walls: &[gcs_core::brep::geom::Surface;2],
    cands: [Option<&gcs_core::brep::topo::Brep>;2],corner: [f64;3],n: usize,tol: f64) -> Vec<Read> {
    use gcs_core::brep::query::{Located,Place};
    use gcs_core::space::{distance,dot,norm,normalised,sub};
    let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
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
        (Located::new(b,tol),(0..b.faces.len()).filter(|&f| b.faces[f].surface == walls[i]).collect())
    }));
    // (the first foot: Newton from a grid over the parameters of the wall's faces, the nearest kept
    // within them grown by a hundredth — the global inverse beside a fold may take the other layer,
    // and remembers the last foot it found)
    let first = |i: usize,p: [f64;3]| -> [f64;2] {
        let Some((located,faces)) = located[i].as_ref().filter(|(_,f)| !f.is_empty()) else { return walls[i].inverse(p) };
        let mut bx = [[f64::INFINITY;2],[f64::NEG_INFINITY;2]];
        for &f in faces { let [lo,hi] = located.parameter_box(f); for k in 0..2 { bx[0][k] = bx[0][k].min(lo[k]); bx[1][k] = bx[1][k].max(hi[k]) } }
        let grow: [f64;2] = std::array::from_fn(|k| 1e-2*(bx[1][k]-bx[0][k]));
        let within = |uv: [f64;2]| (0..2).all(|k| uv[k] >= bx[0][k]-grow[k] && uv[k] <= bx[1][k]+grow[k]);
        (0..=8).flat_map(|a| (0..=8).map(move |b| (a,b))).filter_map(|(a,b)| {
            let hint = [bx[0][0]+(bx[1][0]-bx[0][0])*a as f64/8.,bx[0][1]+(bx[1][1]-bx[0][1])*b as f64/8.];
            walls[i].foot_from(p,hint).filter(|&uv| within(uv))
        }).min_by(|x,y| distance(walls[i].point(*x),p).total_cmp(&distance(walls[i].point(*y),p))).unwrap_or_else(|| walls[i].inverse(p))
    };
    let mut feet: [[f64;2];2] = std::array::from_fn(|i| first(i,c.point(far)));
    let mut out = Vec::new();
    for (k,&t) in ts.iter().enumerate() {
        let p = c.point(t);
        let tangent = normalised(c.d1(t).1).unwrap_or([0.;3]);
        // (the walked foot standing off by more than `ON_CURVE` tolerances, the nearer of it and one
        // found afresh from the grid: Newton stalls on a fold, its area factor 2e-10 there — the
        // heel's crossing's end on the flank's fold rail read 1.5e-5 off it, the foot left where the
        // curve met the rail, and its grid's foot 3e-9)
        for i in 0..2 {
            if let Some(uv) = walls[i].foot_from(p,feet[i]) { feet[i] = uv }
            if distance(walls[i].point(feet[i]),p) > gcs_core::brep::tolerant::ON_CURVE*tol {
                let afresh = first(i,p);
                if distance(walls[i].point(afresh),p) < distance(walls[i].point(feet[i]),p) { feet[i] = afresh }
            }
        }
        let off: [f64;2] = std::array::from_fn(|i| distance(walls[i].point(feet[i]),p));
        let inverse: [f64;2] = std::array::from_fn(|i| distance(walls[i].point(walls[i].inverse(p)),p));
        let fold: [f64;2] = std::array::from_fn(|i| walls[i].area_factor(feet[i]));
        // how far a point of wall `i` stands out of its faces, past their nearest edge
        let out_of = |i: usize,q: [f64;3]| -> Option<f64> {
            let (located,faces) = located[i].as_ref()?;
            let b = cands[i]?;
            let (edge,_) = faces.iter().flat_map(|&f| b.faces[f].loops.iter().flatten()).map(|u| (located.nearest(u.edge,q).1,u.edge))
                .fold((f64::INFINITY,0),|a,b| if b.0 < a.0 { b } else { a });
            let inside = faces.iter().any(|&f| located.face_place(f,q) != Place::Out);
            Some(if inside { -edge } else { edge })
        };
        let outside: [Option<f64>;2] = std::array::from_fn(|i| out_of(i,walls[i].point(feet[i])));
        let nearest: [Option<u32>;2] = std::array::from_fn(|i| {
            let (located,faces) = located[i].as_ref()?;
            let q = walls[i].point(feet[i]);
            faces.iter().flat_map(|&f| cands[i].unwrap().faces[f].loops.iter().flatten()).map(|u| (located.nearest(u.edge,q).1,u.edge))
                .min_by(|a,b| a.0.total_cmp(&b.0)).map(|x| x.1)
        });
        // the meeting in the plane through `p` square to the curve, by Newton on `(u, s, u′, s′)`
        let mut meeting = None;
        let mut truth = [None;2];
        let mut x = [feet[0][0],feet[0][1],feet[1][0],feet[1][1]];
        for _ in 0..50 {
            let (pa,au,av) = walls[0].d1([x[0],x[1]]);
            let (pb,bu,bv) = walls[1].d1([x[2],x[3]]);
            let r = sub(pa,pb);
            let f = [r[0],r[1],r[2],dot(sub(pa,p),tangent)];
            if norm(r) <= 1e-3*tol && f[3].abs() <= 1e-3*tol {
                meeting = Some(distance(pa,p));
                truth = [out_of(0,pa),out_of(1,pb)];
                break
            }
            let j = [[au[0],av[0],-bu[0],-bv[0]],[au[1],av[1],-bu[1],-bv[1]],[au[2],av[2],-bu[2],-bv[2]],[dot(au,tangent),dot(av,tangent),0.,0.]];
            let Some(d) = solve4(j,f.map(|v| -v)) else { break };
            for q in 0..4 { x[q] += d[q] }
            if !x.iter().all(|v| v.is_finite()) { break }
        }
        out.push(Read {from:along[k],foot:feet,edge:nearest,off,inverse,fold,out:outside,meeting,truth});
    }
    out
}

/// `J d = b` for a 4×4 `J`, by elimination with partial pivoting; none where `J` is singular.
fn solve4(mut j: [[f64;4];4],mut b: [f64;4]) -> Option<[f64;4]> {
    for c in 0..4 {
        let p = (c..4).max_by(|&x,&y| j[x][c].abs().total_cmp(&j[y][c].abs()))?;
        if !(j[p][c].abs() > 1e-300) { return None }
        j.swap(c,p);
        b.swap(c,p);
        for r in c+1..4 {
            let m = j[r][c]/j[c][c];
            for k in c..4 { j[r][k] -= m*j[c][k] }
            b[r] -= m*b[c];
        }
    }
    let mut x = [0.;4];
    for c in (0..4).rev() { x[c] = (b[c]-(c+1..4).map(|k| j[c][k]*x[k]).sum::<f64>())/j[c][c] }
    Some(x)
}

/// The crossings the general road gives an edge's fan and the wall of a face of it (#1038), each
/// with its walls, the rails they share and the candidates each wall is a face of — the fan's
/// first.
fn fan_crossings<'g>(candidates: &'g [gcs_core::brep::topo::Brep],given: &'g [gcs_core::brep::boolean::Given])
    -> Vec<(usize,&'g gcs_core::brep::geom::Curve,[gcs_core::brep::geom::Surface;2],Vec<&'g gcs_core::brep::geom::Curve>,[Option<&'g gcs_core::brep::topo::Brep>;2])> {
    use gcs_core::brep::geom::Curve;
    let of = |s: &gcs_core::brep::geom::Surface| candidates.iter().find(|c| c.faces.iter().any(|f| f.surface == *s));
    let named = |c: Option<&gcs_core::brep::topo::Brep>,what: &str| c.is_some_and(|c| c.faces.iter().all(|f| f.name.starts_with(what)));
    let mut out = Vec::new();
    for (g,m) in given.iter().enumerate() {
        let [a,b] = [of(&m.surfaces[0]),of(&m.surfaces[1])];
        let fan = if named(a,"edge") && named(b,"face") { 0 } else if named(b,"edge") && named(a,"face") { 1 } else { continue };
        let walls = [m.surfaces[fan].clone(),m.surfaces[1-fan].clone()];
        let cands = if fan == 0 { [a,b] } else { [b,a] };
        let rails: Vec<&Curve> = m.curves.iter().filter(|c| matches!(c,Curve::Rail(..))).collect();
        for c in m.curves.iter().filter(|c| !matches!(c,Curve::Rail(..))) { out.push((g,c,walls.clone(),rails.clone(),cands)) }
    }
    out
}

/// The toe's and the heel's corners of the hypoid's flank where its toe edge's and heel edge's
/// fans' crossings with the flank's wall are born (#1038, read from the trim refused).
const HYPOID_CORNERS: [[f64;3];2] = [[18.910841758378854,8.625359215436449,11.445748494988973],[29.745362093,10.213285133,15.461811275]];

/// The corner of `HYPOID_CORNERS` nearer `c`'s nearer end, and how far that end stands from it.
fn nearer_corner(c: &gcs_core::brep::geom::Curve) -> ([f64;3],f64) {
    use gcs_core::space::distance;
    let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
    HYPOID_CORNERS.iter().map(|&q| (q,distance(c.point(t0),q).min(distance(c.point(t1),q)))).min_by(|a,b| a.1.total_cmp(&b.1)).unwrap()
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

/// **Where the crossings given beside the hypoid's corners stray** (#1038): of the general road's
/// candidates over `roll`, each crossing given an edge's fan and the wall of a face of it whose
/// nearer end stands within a hundredth of the tool's size of a corner of `HYPOID_CORNERS` (the
/// reach `general::completed` carries a branch on to its corner from) read by `read_crossing`
/// within that reach: how many were read, and each wall a reading stands farther off than
/// `ON_CURVE` tolerances — and, of a crossing ending on the corner (within `ON_CURVE` tolerances of
/// it), where a reading stands farther out of the fan's faces than `FLAT` tolerances.
fn strays_beside_corners(roll: [f64;2]) -> (usize,Vec<String>) {
    let (tooth,path) = hypoid_tooth();
    let tol = tolerance_of(&hypoid_blank());
    let within = 1e-2*tooth.size();
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let (on,flat) = (gcs_core::brep::tolerant::ON_CURVE*tol,gcs_core::brep::tolerant::FLAT*tol);
    if std::env::var("SOLVENT_STRAYS").is_ok() { println!("the tool's size {}, read within {within}",tooth.size()) }
    let mut read = 0;
    let mut strays = Vec::new();
    for (g,c,walls,_,cands) in &fan_crossings(&candidates,&given) {
        let (q,gap) = nearer_corner(c);
        if gap > within { continue }
        read += 1;
        let (off,off_at,out,out_at) = worst(&read_crossing(c,walls,*cands,q,64,tol),gap,within);
        let what = format!("given {g}'s {}, its end {gap:.1e} from {q:?},",c.kind());
        for (i,wall) in ["the fan's wall","the flank's wall"].iter().enumerate() {
            if off[i] > on { strays.push(format!("{what} stands {:.2e} off {wall} {:.2e} along it",off[i],off_at[i])) }
        }
        if gap <= on && out[0] > flat { strays.push(format!("{what} stands {:.2e} out of the fan's face {:.2e} along it",out[0],out_at[0])) }
    }
    (read,strays)
}

/// **The crossings given beside a corner, chained from it** (#1038): of the general road's
/// candidates over `roll`, the crossings an edge's fan and the wall of a face of it are given, each
/// chain from corner `q` outward — a crossing with an end on `q`, then the one sharing its other end,
/// and so on until one runs past a hundredth of the tool's size — each piece read by `read_crossing`
/// within that reach: its kind and ends, and where a reading stands farther than `ON_CURVE`
/// tolerances off either wall or than `FLAT` tolerances out of the fan's faces; and whether it runs
/// past that reach.
fn chains_from_corner(roll: [f64;2],q: [f64;3]) -> Vec<(Vec<String>,Vec<String>,bool)> {
    use gcs_core::space::distance;
    let (tooth,path) = hypoid_tooth();
    let tol = tolerance_of(&hypoid_blank());
    let within = 1e-2*tooth.size();
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,roll,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let (on,flat) = (gcs_core::brep::tolerant::ON_CURVE*tol,gcs_core::brep::tolerant::FLAT*tol);
    let crossings = fan_crossings(&candidates,&given);
    let ends = |k: usize| { let c = crossings[k].1; let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap(); [c.point(t0),c.point(t1)] };
    let mut chains = Vec::new();
    for start in (0..crossings.len()).filter(|&k| ends(k).iter().any(|&p| distance(p,q) <= on)) {
        let mut chain = vec![start];
        let mut far = ends(start).into_iter().max_by(|a,b| distance(*a,q).total_cmp(&distance(*b,q))).unwrap();
        while distance(far,q) <= within {
            let Some(next) = (0..crossings.len()).find(|j| !chain.contains(j) && ends(*j).iter().any(|&p| distance(p,far) <= on)) else { break };
            far = ends(next).into_iter().max_by(|a,b| distance(*a,far).total_cmp(&distance(*b,far))).unwrap();
            chain.push(next);
        }
        let (mut pieces,mut strays) = (Vec::new(),Vec::new());
        for &k in &chain {
            let (g,c,walls,_,cands) = &crossings[k];
            let [a,b] = ends(k);
            let gap = distance(a,q).min(distance(b,q));
            let what = format!("given {g}'s {} from {a:?} to {b:?}",c.kind());
            let (off,off_at,out,out_at) = worst(&read_crossing(c,walls,*cands,q,64,tol),gap,within);
            for (i,wall) in ["the fan's wall","the flank's wall"].iter().enumerate() {
                if off[i] > on { strays.push(format!("{what} stands {:.2e} off {wall} {:.2e} along it",off[i],off_at[i])) }
            }
            if out[0] > flat { strays.push(format!("{what} stands {:.2e} out of the fan's face {:.2e} along it",out[0],out_at[0])) }
            pieces.push(what);
        }
        chains.push((pieces,strays,distance(far,q) > within));
    }
    chains
}

/// **The toe's crossing ends on the rail it cannot be told from, within the fan's face** (#1038,
/// `general::ended_on_rail`): over −27° to −19° of the hypoid's roll — the toe edge's fan's face
/// over −24.5° to −20.9°, the toe corner its flank's fold passes its toe edge at — a chain of the
/// crossings the toe edge's fan and the flank's wall are given runs from that corner out past a
/// hundredth of the tool's size (0.197), every piece within `ON_CURVE` tolerances (7.0e-7) of each
/// wall and no farther than `FLAT` tolerances (1.4e-6) out of the fan's faces there
/// (`chains_from_corner`, `read_crossing`: beside the flank's fold, its area factor down to 1e-10,
/// the global inverse may take the other layer and Newton stall). Toward the corner the walls meet
/// ever more shallowly and the trace may fall either side of the fan's rail; run out across it,
/// the fan's face is not parted and the trim refuses
/// (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`). Ended on the flank's fold rail where it
/// leaves the fan (1.5e-2 out), by a chord (1.3e-5), and run on to the corner along the rail, the
/// three pieces lie in the face. (Before: the trace stopped 1.8e-5 short and was carried on to the
/// corner 6.1e-6 out of the fan's face. Over this roll two more chains reach the corner: branches
/// the march traced from a seed beside the stretch's end, 8.8e-5 off both walls, each carried on
/// to the corner — `an_edges_fan_and_its_faces_wall_…`, not given over the whole roll.)
#[test]
fn the_toes_crossing_ends_on_the_rail_it_cannot_be_told_from() {
    let chains = chains_from_corner([-27f64.to_radians(),-19f64.to_radians()],HYPOID_CORNERS[0]);
    let said = chains.iter().map(|(p,s,r)| format!("{}{}\n  {}",p.join("\n then "),if *r { "" } else { ", short" },s.join("\n  "))).collect::<Vec<_>>().join("\n");
    if std::env::var("SOLVENT_STRAYS").is_ok() { println!("{said}") }
    assert!(chains.iter().any(|(_,s,r)| *r && s.is_empty()),"no chain from the toe's corner lies on both walls within the fan's face:\n{said}");
}

/// **The toe's crossing ends on its rail whichever side of it the trace falls** (#1038,
/// `general::ended_on_rail_of`): the toe's crossing as given over −27° to −19° — the chain from its
/// corner of `the_toes_crossing_ends_on_the_rail_it_cannot_be_told_from`, its branch, chord and the
/// rail's stretch — laid as one polyline and moved across the walls' meeting by `f` of the reach a
/// point within `ON_CURVE` tolerances of both may stray by there (`ON_CURVE tol / sine`, along the
/// two normals' difference; no farther than `|f|/100` of its distance from the corner, where the
/// sine goes to nought), for `f` from −3/4 to 3/4: each so moved stands within the tolerance of
/// both walls, a trace either side of the fan's rail and of the flank's fold rail (2.3e-4 across
/// beside `P`, the first trace 2.8e-5 across), and is ended on the rail; each piece it is given as
/// stands within `ON_CURVE` tolerances of both walls and no farther than `FLAT` tolerances out of
/// either wall's faces, within a hundredth of the tool's size of the corner. (Now: moved by a
/// quarter of its reach outward it is ended, by a chord 1.9e-2 long; moved otherwise, no point of
/// it out from the rail stands in both walls' faces with a chord to `P` on both walls, and it is
/// left to `completed`'s march: the rule holds where it is taken, but is not taken whichever side
/// the trace falls.)
#[test]
#[ignore = "red: #1038, the toe's crossing moved within its reach is ended on its rail at one of six offsets"]
fn the_toes_crossing_ends_on_its_rail_whichever_side_it_falls() {
    use gcs_core::brep::geom::Curve;
    use gcs_core::space::{add,cross,distance,dot,norm,normalised,scale,sub};
    use std::sync::Arc;
    let (tooth,path) = hypoid_tooth();
    let tol = tolerance_of(&hypoid_blank());
    let q = HYPOID_CORNERS[0];
    let within = 1e-2*tooth.size();
    let (on,flat) = (gcs_core::brep::tolerant::ON_CURVE*tol,gcs_core::brep::tolerant::FLAT*tol);
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,[-27f64.to_radians(),-19f64.to_radians()],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let crossings = fan_crossings(&candidates,&given);
    let ends = |c: &Curve| { let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap(); [c.point(t0),c.point(t1)] };
    // the chain from the corner, its first piece the longest ending there: the rail's stretch
    let start = (0..crossings.len()).filter(|&k| ends(crossings[k].1).iter().any(|&p| distance(p,q) <= on))
        .max_by(|&x,&y| { let l = |k: usize| { let [a,b] = ends(crossings[k].1); distance(a,b) }; l(x).total_cmp(&l(y)) }).expect("no crossing ends on the toe's corner");
    let (_,_,walls,_,cands) = &crossings[start];
    let mut chain = vec![start];
    let mut far = q;
    loop {
        let last = *chain.last().unwrap();
        far = ends(crossings[last].1).into_iter().max_by(|a,b| distance(*a,far).total_cmp(&distance(*b,far))).unwrap();
        if distance(far,q) > within { break }
        let Some(next) = (0..crossings.len()).find(|j| !chain.contains(j) && ends(crossings[*j].1).iter().any(|&p| distance(p,far) <= on)) else { break };
        chain.push(next);
    }
    assert!(chain.len() >= 2,"the toe's crossing is not chained from its corner: {chain:?}");
    // its points from the far end to the corner, each with both walls' feet (`read_crossing`)
    let mut pts: Vec<([f64;3],[[f64;2];2])> = Vec::new();
    for &k in chain.iter().rev() {
        let c = crossings[k].1;
        let reads = read_crossing(c,walls,*cands,q,64,tol);
        // (`read_crossing` reads from the far end in; its points are the curve's at the same spread)
        let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
        let (fa,ne) = if distance(c.point(t0),q) >= distance(c.point(t1),q) { (t0,t1) } else { (t1,t0) };
        let mut fs: Vec<f64> = (0..=64).map(|k| k as f64/64.).collect();
        for k in 0..64 { let g = 10f64.powf(-7.*k as f64/64.); fs.push(g); fs.push(1.-g) }
        fs.sort_by(|a,b| a.total_cmp(b));
        fs.dedup();
        assert_eq!(fs.len(),reads.len());
        for (f,r) in fs.iter().zip(&reads) {
            let x = c.point(fa+(ne-fa)*f);
            if pts.last().is_none_or(|p| distance(p.0,x) > 1e-3*tol) { pts.push((x,r.foot)) }
        }
    }
    let normal = |i: usize,uv: [f64;2]| { let (_,du,dv) = walls[i].d1(uv); normalised(cross(du,dv)).unwrap() };
    let mut failures = Vec::new();
    for f in [-0.75,-0.5,-0.25,0.25,0.5,0.75] {
        let moved: Vec<[f64;3]> = pts.iter().map(|&(x,feet)| {
            let (na,nb) = (normal(0,feet[0]),normal(1,feet[1]));
            let na = if dot(na,nb) < 0. { scale(na,-1.) } else { na };
            let sine = norm(cross(na,nb));
            let Some(d) = normalised(sub(na,nb)) else { return x };
            add(x,scale(d,(f*on/sine.max(1e-300)).abs().min(0.01*f.abs()*distance(x,q))*f.signum()))
        }).collect();
        let mut params = vec![0.];
        for w in moved.windows(2) { params.push(params.last().unwrap()+distance(w[0],w[1]).max(1e-300)) }
        let c = Curve::BSpline(Arc::new(gcs_core::brep::nurbs::interpolate(&moved,&params,1).unwrap()));
        let ([a,b],[sa,sb]) = ([cands[0].unwrap(),cands[1].unwrap()],[&walls[0],&walls[1]]);
        let Some((kept,end)) = gcs_core::brep::swept::general::ended_on_rail_of(&c,[sa,sb],[a,b],q,tooth.size(),tol) else {
            failures.push(format!("moved by {f} of its reach: not ended on the rail"));
            continue
        };
        for piece in std::iter::once(&kept).chain(&end) {
            let [p0,p1] = ends(piece);
            let gap = distance(p0,q).min(distance(p1,q));
            let (off,off_at,out,out_at) = worst(&read_crossing(piece,walls,*cands,q,64,tol),gap,within);
            for i in 0..2 {
                if off[i] > on { failures.push(format!("moved by {f}: a piece from {p0:?} to {p1:?} stands {:.2e} off wall {i} {:.2e} along it",off[i],off_at[i])) }
                if out[i] > flat { failures.push(format!("moved by {f}: a piece from {p0:?} to {p1:?} stands {:.2e} out of wall {i}'s faces {:.2e} along it",out[i],out_at[i])) }
            }
        }
    }
    assert!(failures.is_empty(),"{}",failures.join("\n"));
}

/// **Every crossing an edge's fan and its face's wall are given beside a corner lies on both, within
/// the fan's face** (#1038): the fast test's reading (`strays_beside_corners`) over −30° to −15°,
/// nothing left out. (Now: two branches traced from a seed on the next stretch's rail 2.3e-2 from
/// the toe corner stand 4.4e-6 and 8.5e-6 off both walls 4.9e-2 along it — a stretch's end beside
/// the corner, not the corner's crossing; over the whole roll,
/// `the_hypoids_crossings_beside_its_corners_lie_on_both_within_the_fans_face`, none is given.)
#[test]
#[ignore = "red: branches the march traces from a seed beside a stretch's end, 8.5e-6 off their walls"]
fn an_edges_fan_and_its_faces_wall_are_given_crossings_beside_the_corner_on_both_within_the_fans_face() {
    let (read,strays) = strays_beside_corners([-30f64.to_radians(),-15f64.to_radians()]);
    assert!(read > 0,"no crossing given beside a corner");
    assert!(strays.is_empty(),"of {read} crossings beside a corner:\n{}",strays.join("\n"));
}

/// **The hypoid's crossings beside its corners lie on both their walls, within the fan's face, over
/// its whole roll** (#1038): `strays_beside_corners` over −70° to 70°, the roll the tooth space is
/// cut over (`the_hypoid_gears_tooth_space_is_cut_by_its_pinion`), nothing left out, its candidates
/// made in 9.5 s: the toe's crossing ended on the flank's fold rail 1.5e-2 from its corner, the
/// heel's 1.1e-2 from its own. (Before, the toe's, traced to 5.7e-8 of its corner, ran 2.8e-5 out of
/// the toe edge's fan's face across its rail 4.2e-3 behind that end; the heel's, carried on to its
/// corner, 8.5e-6 out.)
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 20 s: the hypoid's candidates over its whole roll")]
fn the_hypoids_crossings_beside_its_corners_lie_on_both_within_the_fans_face() {
    let (read,strays) = strays_beside_corners([-70f64.to_radians(),70f64.to_radians()]);
    assert!(read > 0,"no crossing given beside a corner");
    assert!(strays.is_empty(),"of {read} crossings beside a corner:\n{}",strays.join("\n"));
}

/// **A tool: the crossings of an edge's fan and its face's wall read** (#1038): over the roll in
/// degrees `$SOLVENT_ROLL` (`lo,hi`; −25,−20 by default), or of the trim dumped into
/// `$SOLVENT_REPLAY`, each crossing near a corner of `HYPOID_CORNERS` read by `read_crossing` and
/// its readings within `$SOLVENT_NEAR` (0.1) of the corner printed, from the corner out; with
/// `$SOLVENT_STRAYS` set, `strays_beside_corners` over the roll alone.
#[test]
#[ignore = "a tool: the hypoid's fans' crossings read against their walls, #1038"]
fn the_hypoid_fans_crossings_read() {
    let tol = tolerance_of(&hypoid_blank());
    let near: f64 = std::env::var("SOLVENT_NEAR").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1);
    if std::env::var("SOLVENT_STRAYS").is_ok() {
        let roll: Vec<f64> = std::env::var("SOLVENT_ROLL").unwrap_or("-25,-20".into()).split(',').map(|v| v.trim().parse::<f64>().unwrap().to_radians()).collect();
        let at = std::time::Instant::now();
        let (read,strays) = strays_beside_corners([roll[0],roll[1]]);
        println!("over {roll:?}, {read} crossings beside a corner read in {:.1} s, {} strays:\n{}",at.elapsed().as_secs_f64(),strays.len(),strays.join("\n"));
        return
    }
    let (candidates,given) = match std::env::var("SOLVENT_REPLAY") {
        Ok(dir) => { let t = gcs_core::brep::swept::dump::load_trim(std::path::Path::new(&dir)).unwrap(); (t.candidates,t.given) }
        Err(_) => {
            let roll: Vec<f64> = std::env::var("SOLVENT_ROLL").unwrap_or("-25,-20".into()).split(',').map(|v| v.trim().parse::<f64>().unwrap().to_radians()).collect();
            let (tooth,path) = hypoid_tooth();
            let at = std::time::Instant::now();
            let made = gcs_core::brep::swept::general::candidates(&tooth,&path,[roll[0],roll[1]],tol).unwrap_or_else(|u| panic!("{u:?}"));
            println!("candidates over {roll:?} in {:.1} s",at.elapsed().as_secs_f64());
            made
        }
    };
    println!("tol {tol:e}, ON_CURVE tol {:e}",gcs_core::brep::tolerant::ON_CURVE*tol);
    for (g,c,walls,rails,cands) in fan_crossings(&candidates,&given) {
        let (q,gap) = nearer_corner(c);
        let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
        println!("\ngiven {g}: a {} from {:?} to {:?}, its nearer end {gap:.2e} from {q:?}, {} rails",c.kind(),c.point(t0),c.point(t1),rails.len());
        let reads = read_crossing(c,&walls,cands,q,64,tol);
        let (off,off_at,out,out_at) = worst(&reads,0.,f64::INFINITY);
        println!("  worst: off fan {:.2e} at {:.2e}, off flank {:.2e} at {:.2e}; out of fan's face {:.2e} at {:.2e}, of flank's {:.2e} at {:.2e}",
            off[0],off_at[0],off[1],off_at[1],out[0],out_at[0],out[1],out_at[1]);
        if gap > near { continue }
        if let Some(b) = cands[0] {
            let at = |p: [f64;3]| walls[0].foot_from(p,walls[0].inverse(p)).unwrap_or([f64::NAN;2]);
            for f in (0..b.faces.len()).filter(|&f| b.faces[f].surface == walls[0]) {
                for u in b.faces[f].loops.iter().flatten() {
                    let e = &b.edges[u.edge as usize];
                    let [p0,p1] = e.v.map(|v| b.vertices[v as usize].p);
                    let gap = gcs_core::space::distance(p0,q).min(gcs_core::space::distance(p1,q));
                    if gap > near { continue }
                    println!("  fan's face {f} ({}) edge {}: {:?} from {p0:?} (u, s) {:?} to {p1:?} {:?}",b.faces[f].name,u.edge,
                        match &e.curve { gcs_core::brep::topo::EdgeCurve::Curve(c) => c.kind(),_ => "degenerate" },at(p0),at(p1));
                }
            }
        }
        println!("  {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>9} {:>12} {:>13} {}","from","off fan","off flank","inv fan","inv flank","meeting","true fan","true fl","out fan","out flank","fold fan","fold fl","fan u","fan s","edges");
        let f = |x: Option<f64>| x.map_or("-".into(),|v| format!("{v:.2e}"));
        for r in reads.iter().rev().filter(|r| r.from <= near) {
            println!("  {:9.2e} {:9.2e} {:9.2e} {:9.2e} {:9.2e} {:>9} {:>9} {:>9} {:>9} {:>9} {:9.2e} {:9.2e} {:12.9} {:13.10} {:?}",r.from,r.off[0],r.off[1],
                r.inverse[0],r.inverse[1],f(r.meeting),f(r.truth[0]),f(r.truth[1]),f(r.out[0]),f(r.out[1]),r.fold[0],r.fold[1],r.foot[0][0],r.foot[0][1],r.edge);
        }
    }
}

/// The foot of `p` on wall `s` among its faces `faces` of `b`: Newton from a grid over each face's
/// parameters, the nearest kept (#1038; beside a fold the global inverse may take the other layer).
fn grid_foot(s: &gcs_core::brep::geom::Surface,located: &gcs_core::brep::query::Located,faces: &[usize],p: [f64;3]) -> Option<[f64;2]> {
    use gcs_core::space::distance;
    faces.iter().flat_map(|&f| {
        let [lo,hi] = located.parameter_box(f);
        (0..=8).flat_map(move |i| (0..=8).map(move |j| [lo[0]+(hi[0]-lo[0])*i as f64/8.,lo[1]+(hi[1]-lo[1])*j as f64/8.]))
    }).filter_map(|g| s.foot_from(p,g)).min_by(|x,y| distance(s.point(*x),p).total_cmp(&distance(s.point(*y),p)))
}

/// One station of the exact meeting of two walls beside a corner `q` (#1038): `x = (u, s, u′, s′)`
/// solving `a(u, s) = b(u′, s′)` with the point `r` from `q`, by Newton from `x`; the solution and
/// the residual `|a − b|` it settled to, none where it does not settle.
fn exact_meeting(walls: &[gcs_core::brep::geom::Surface;2],q: [f64;3],r: f64,mut x: [f64;4],tol: f64) -> Option<([f64;4],f64)> {
    use gcs_core::space::{distance,dot,norm,scale,sub};
    let mut best: Option<([f64;4],f64)> = None;
    for _ in 0..80 {
        let (pa,au,av) = walls[0].d1([x[0],x[1]]);
        let (pb,bu,bv) = walls[1].d1([x[2],x[3]]);
        let d = sub(pa,pb);
        let rq = distance(pa,q);
        let f = [d[0],d[1],d[2],rq-r];
        let res = norm(d).max(f[3].abs());
        if best.is_none_or(|b| res < b.1) { best = Some((x,res)) }
        if res <= 1e-15*q.iter().map(|v| v.abs()).fold(1.,f64::max) { break }
        let g = scale(sub(pa,q),1./rq.max(1e-300));
        let j = [[au[0],av[0],-bu[0],-bv[0]],[au[1],av[1],-bu[1],-bv[1]],[au[2],av[2],-bu[2],-bv[2]],[dot(g,au),dot(g,av),0.,0.]];
        let Some(step) = solve4(j,f.map(|v| -v)) else { break };
        for k in 0..4 { x[k] += step[k] }
        if !x.iter().all(|v| v.is_finite()) { break }
    }
    best.filter(|b| b.1 <= 1e-3*tol)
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
    use gcs_core::brep::query::{Located,Place};
    use gcs_core::space::{add,distance,scale,sub};
    let tol = tolerance_of(&hypoid_blank());
    let q = HYPOID_CORNERS[0];
    let (tooth,path) = hypoid_tooth();
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,[-27f64.to_radians(),-19f64.to_radians()],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let crossings = fan_crossings(&candidates,&given);
    let far = |c: &gcs_core::brep::geom::Curve| { let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap(); distance(c.point(t0),q).max(distance(c.point(t1),q)) };
    let (_,c,walls,_,cands) = crossings.iter().filter(|x| nearer_corner(x.1).0 == q && nearer_corner(x.1).1 <= 1e-2*tooth.size())
        .max_by(|x,y| far(x.1).total_cmp(&far(y.1))).expect("no crossing beside the toe's corner");
    let brs = [cands[0].unwrap(),cands[1].unwrap()];
    let faces: [Vec<usize>;2] = std::array::from_fn(|w| (0..brs[w].faces.len()).filter(|&f| brs[w].faces[f].surface == walls[w]).collect());
    let place = |w: usize,p: [f64;3]| -> Place {
        let l = Located::new(brs[w],tol);
        let places: Vec<Place> = faces[w].iter().map(|&f| l.face_place(f,p)).collect();
        if places.contains(&Place::In) { Place::In } else if places.contains(&Place::On) { Place::On } else { Place::Out }
    };
    // the meeting's points, by Newton on spheres about the corner from the crossing's point 6e-2 out
    // (the stations of `the_exact_meeting_beside_a_corner_read`, those 1.5e-3 and more from the corner)
    let (from,least,stations) = (6e-2,1e-9,40);
    let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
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
    let (s_,p_) = ([18.931190019292767,8.633940647173308,11.457631648072045],[18.922657813384212,8.630342758744812,11.452672227614535]);
    let chord: Vec<[f64;3]> = (1..8).map(|k| { let y = add(p_,scale(sub(s_,p_),k as f64/8.)); walls[1].point(grid_foot(&walls[1],&Located::new(brs[1],tol),&faces[1],y).unwrap()) }).collect();
    let warmers = [q,s_,p_,[19.79648845266412,8.998962399927095,11.97330359788752],[19.253442000047865,8.767554466697305,11.603729554391068]];
    let mut wrong = Vec::new();
    for warmer in std::iter::once(None).chain(warmers.iter().map(Some)) {
        if let Some(&w) = warmer { let _ = walls[1].inverse(w); }
        for &(r,pts) in &points { for w in 0..2 {
            let got = place(w,pts[w]);
            if got != Place::In { wrong.push(format!("the meeting {r:.2e} from the corner read {got:?} in {} after {warmer:?}",["the fan's faces","the flank's faces"][w])) }
        } }
    }
    // each of the chord's points read from no start this thread keeps, and again after the
    // flank's inverse is asked at each point of `warmers` alone
    let forget = gcs_core::brep::util::warm::forget;
    for (k,&y) in chord.iter().enumerate() {
        forget();
        let cold = place(1,y);
        for &w in &warmers {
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
    use gcs_core::brep::query::{Located,Place};
    use gcs_core::brep::topo::EdgeCurve;
    use gcs_core::space::{cross,distance,dot,norm,normalised};
    let tol = tolerance_of(&hypoid_blank());
    let roll: Vec<f64> = std::env::var("SOLVENT_ROLL").unwrap_or("-27,-19".into()).split(',').map(|v| v.trim().parse::<f64>().unwrap().to_radians()).collect();
    let corner: usize = std::env::var("SOLVENT_CORNER").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let from: f64 = std::env::var("SOLVENT_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(6e-2);
    let least: f64 = std::env::var("SOLVENT_LEAST").ok().and_then(|v| v.parse().ok()).unwrap_or(1e-9);
    let q = HYPOID_CORNERS[corner];
    let (tooth,path) = hypoid_tooth();
    let (candidates,given) = gcs_core::brep::swept::general::candidates(&tooth,&path,[roll[0],roll[1]],tol).unwrap_or_else(|u| panic!("{u:?}"));
    let crossings = fan_crossings(&candidates,&given);
    // the crossing reaching farthest from the corner among those ending beside it
    let (_,c,walls,_,cands) = crossings.iter().filter(|x| nearer_corner(x.1).0 == q && nearer_corner(x.1).1 <= 1e-2*tooth.size())
        .max_by(|x,y| { let far = |c: &gcs_core::brep::geom::Curve| { let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap(); distance(c.point(t0),q).max(distance(c.point(t1),q)) }; far(x.1).total_cmp(&far(y.1)) })
        .expect("no crossing beside the corner");
    let (a,b) = (cands[0].unwrap(),cands[1].unwrap());
    let located = [Located::new(a,tol),Located::new(b,tol)];
    let faces: [Vec<usize>;2] = std::array::from_fn(|w| { let br = [a,b][w]; (0..br.faces.len()).filter(|&f| br.faces[f].surface == walls[w]).collect() });
    println!("tol {tol:e}; the fan's faces {:?}, the flank's {:?}",faces[0].iter().map(|&f| &a.faces[f].name).collect::<Vec<_>>(),faces[1].iter().map(|&f| &b.faces[f].name).collect::<Vec<_>>());
    // each wall's edges through the corner
    let mut edges: Vec<(usize,u32,String)> = Vec::new();
    for w in 0..2 {
        let br = [a,b][w];
        let mut seen = std::collections::BTreeSet::new();
        for &f in &faces[w] { for u in br.faces[f].loops.iter().flatten() {
            let e = &br.edges[u.edge as usize];
            let ends = e.v.map(|v| br.vertices[v as usize].p);
            if !ends.iter().any(|&p| distance(p,q) <= 4.*tol) || !seen.insert(u.edge) { continue }
            let far = if distance(ends[0],q) <= distance(ends[1],q) { ends[1] } else { ends[0] };
            let name = format!("{}{}",["F","W"][w],edges.iter().filter(|x| x.0 == w).count());
            println!("{name}: {} edge {} of face {} ({}), on to {far:?}, {:.3e} long",["the fan's","the flank's"][w],e.curve.kind(),f,br.faces[f].name,distance(far,q));
            edges.push((w,u.edge,name));
        } }
    }
    let place = |w: usize,p: [f64;3]| -> Place {
        let places: Vec<Place> = faces[w].iter().map(|&f| located[w].face_place(f,p)).collect();
        if places.contains(&Place::In) { Place::In } else if places.contains(&Place::On) { Place::On } else { Place::Out }
    };
    let pl = |p: Place| match p { Place::In => "in",Place::On => "on",Place::Out => "OUT" };
    // each wall's normal at its faces' middle: which layer a foot stands on
    let middle: [[f64;3];2] = std::array::from_fn(|w| {
        let [lo,hi] = located[w].parameter_box(faces[w][0]);
        let (_,su,sv) = walls[w].d1([0.5*(lo[0]+hi[0]),0.5*(lo[1]+hi[1])]);
        cross(su,sv)
    });
    // the seed: the crossing's point `from` from the corner
    let [t0,t1] = gcs_core::brep::query::curve_domain(c).unwrap();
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
        let reach = gcs_core::brep::tolerant::on_meeting(tol,sine);
        let layer = dot(cross(bu,bv),middle[1]).signum()*walls[1].area_factor([x[2],x[3]]);
        let gaps: String = edges.iter().map(|&(w,e,_)| format!("{:>10.2e}",located[w].nearest(e,[m,mb][w]).1)).collect();
        // each edge's nearest point to the meeting, and its distance from the other wall
        let rails: String = edges.iter().map(|&(w,e,_)| {
            let br = [a,b][w];
            let (te,_) = located[w].nearest(e,m);
            let EdgeCurve::Curve(cv) = &br.edges[e as usize].curve else { return format!("{:>10}","-") };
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
            let Some((d,f,u,t)) = faces[w].iter().flat_map(|&f| br.faces[f].loops.iter().flatten().map(move |u| (f,u)))
                .map(|(f,u)| { let (t,d) = located[w].nearest(u.edge,p); (d,f,u,t) }).min_by(|x,y| x.0.total_cmp(&y.0)) else { return String::new() };
            let e = &br.edges[u.edge as usize];
            let hint = u.pcurve.at(t,e,&br.faces[f].surface,&br.vertices);
            let raw = walls[w].inverse_near(p,hint);
            let (_,su,sv) = walls[w].d1(raw);
            format!(" e{} {d:.1e} {:.1e} {:+.0e}",u.edge,distance(walls[w].point(raw),p),dot(cross(su,sv),middle[w]).signum()*walls[w].area_factor(raw))
        }).collect();
        println!("{r:9.2e} {res:8.1e} {sine:9.2e} {reach:9.2e} {:>4} {:>4} {layer:6.0e} {gaps} | {rails} |{inv} |{near}",pl(place(0,m)),pl(place(1,mb)));
    }
    // (whether `face_place` reads the same point alike cold and warmed: the k = −8 chord's middle,
    // from `s` to `P`, against the flank's faces, read afresh and after the wall's inverse is asked
    // elsewhere)
    let s_ = [18.931190019292767,8.633940647173308,11.457631648072045];
    let p_ = [18.922657813384212,8.630342758744812,11.452672227614535];
    let mut probes = vec![("mid",gcs_core::space::scale(gcs_core::space::add(s_,p_),0.5))];
    for k in 1..8 { probes.push(("chord",gcs_core::space::add(p_,gcs_core::space::scale(gcs_core::space::sub(s_,p_),k as f64/8.)))) }
    let warmers = [q,s_,p_,[19.79648845266412,8.998962399927095,11.97330359788752],[19.253442000047865,8.767554466697305,11.603729554391068]];
    for (what,x) in probes {
        let foot = grid_foot(&walls[1],&located[1],&faces[1],x).unwrap();
        let on_sheet = walls[1].point(foot);
        let cold = { let l = Located::new(b,tol); faces[1].iter().map(|&f| pl(l.face_place(f,on_sheet))).collect::<Vec<_>>() };
        let warmed: Vec<Vec<&str>> = warmers.iter().map(|&w| { let _ = walls[1].inverse(w); let l = Located::new(b,tol); faces[1].iter().map(|&f| pl(l.face_place(f,on_sheet))).collect() }).collect();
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
    use gcs_core::space::distance;
    let near: f64 = std::env::var("SOLVENT_NEAR").ok().and_then(|v| v.parse().ok()).unwrap_or(5e-2);
    let (tooth,path) = hypoid_tooth();
    let blank = hypoid_blank();
    let tol = tolerance_of(&blank);
    let cut = gcs_core::brep::swept::closed::cut_from(&blank,&tooth,&path,[-70f64.to_radians(),70f64.to_radians()],0.01,tol).unwrap_or_else(|u| panic!("{u:?}"));
    let v = gcs_core::brep::props::volume(&cut);
    let a: f64 = cut.faces.iter().map(|f| gcs_core::brep::props::area(&cut,f)).sum();
    println!("volume {v:?} area {a:?}, {} faces",cut.faces.len());
    for q in HYPOID_CORNERS {
        println!("beside {q:?}:");
        for (i,x) in cut.vertices.iter().enumerate() { if distance(x.p,q) <= near { println!("  vertex {i} {:?} {:.3e} from it",x.p,distance(x.p,q)) } }
        for (i,e) in cut.edges.iter().enumerate() {
            let [p0,p1] = e.v.map(|v| cut.vertices[v as usize].p);
            let mid = match &e.curve { gcs_core::brep::topo::EdgeCurve::Curve(c) => c.point(0.5*(e.t[0]+e.t[1])),_ => p0 };
            if [p0,p1,mid].iter().all(|&p| distance(p,q) > near) { continue }
            let faces: Vec<String> = cut.faces.iter().enumerate().filter(|(_,f)| f.loops.iter().flatten().any(|u| u.edge as usize == i))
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

/// **A dumped trim replayed in the suite's own build** (#1038): the directory `SOLVENT_SWEEP_DUMP`
/// was given (or its `reach`) named by `SOLVENT_REPLAY`, its trim run again under the test profile —
/// a refusal that turns on codegen is replayed where it was met, not by `sweep_probe`'s release build.
#[test]
#[ignore = "a tool: the trim dumped into $SOLVENT_REPLAY, replayed"]
fn a_dumped_trim_replayed() {
    let dir = std::env::var("SOLVENT_REPLAY").expect("SOLVENT_REPLAY names a dumped trim's directory");
    let t = gcs_core::brep::swept::dump::load_trim(std::path::Path::new(&dir)).unwrap();
    match t.replay() {
        Ok((b,report)) => println!("built: {} faces, volume {}; {report:?}",b.faces.len(),gcs_core::brep::props::volume(&b)),
        Err(why) => println!("refused: {why:?}"),
    }
}
