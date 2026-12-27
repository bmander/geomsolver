//! **Tumbling tori the tube road refuses, each as plain as it refuses** (#880 T1f): brep-bench's
//! crossed members (`Tumble::crossed`) fuzzed — their ten numbers jittered by a seed, each sweep
//! built by `closed::ring` as the bench's runner builds it, and those built held against the exact
//! sweep at random points (none was built wrong) — and each refusal's class (its words, its numbers
//! dropped) shrunk to the fewest numbers moved off the member and those rounded, the refusal kept.
//! Each is a gate of what is **not yet** built: the day one builds, its test fails, and becomes the
//! test that it builds — checked, and its volume against the exact sweep's. Three have: the ring
//! road's refusals of a whole torus are the tube road's to build (`closed::ring`), held to the
//! sweep's boundary (`tube::faces::held`).
use crate::common::bench::Tumble;

/// The tumble swept, refused, the refusal saying `why`.
fn refused(t: Tumble,why: &str) {
    let clock = std::time::Instant::now();
    match t.ring() {
        Ok(b) => panic!("{t:?} built, {} faces: the refusal ({why}) is gone — make this its build's test",b.faces().len()),
        Err(e) => {
            let said = format!("{e:?}");
            eprintln!("{t:?} refused in {:?}: {said}",clock.elapsed());
            assert!(said.contains(why),"{t:?} refused, but not for {why}: {said}");
        }
    }
}

/// The forward member, its torus's centre moved off `x`.
fn forward_moved(y: f64) -> Tumble { Tumble {centre:[3.,y,2.],..Tumble::crossed(1.)} }

/// **The forward member with its torus moved 0.015 off its plane, built**: refused at the sewing,
/// three faces along the collar's trim beside the pinch's rim (the double curve from the rim ran into
/// a fold at once and was never traced on the sheet), until the sheets' nets were stretched across the
/// near miss's line (#1027) — 14 faces, every mesh vertex within 3e-7 of the sweep's boundary. Moved
/// 0.021 it built before, 14 faces.
#[test]
fn moved_a_hair_is_built() {
    built(forward_moved(0.015),14,16.5496089991,16.549609);
}

/// The forward member moved 0.02. Settling the partner on its own rim
/// removes a false switch. Previously its trim missed by 1.6e-4.
#[test]
fn the_forward_member_moved_off_its_plane_builds() {
    let t = forward_moved(0.02);
    let b = t.ring().unwrap();
    let (_,_,_,tol) = t.sweep();
    b.check(tol).unwrap();
    assert_eq!(b.faces().len(),14);
    let v = cad_kernel::props::volume(&b);
    assert!((v-16.5292442305).abs() <= 1e-9,"volume {v}");
    check_boundary(t,&b);
}

/// **At 0.025 too**: refused at the sewing, three faces along one edge, until an arc its builder gives
/// twice was sewn as one (`an_arc_given_twice_is_sewn_as_one_edge`).
#[test]
fn the_forward_member_moved_farther_builds() { held_to(forward_moved(0.025),14,16.508926); }

/// **The reverse member with its torus moved 0.08 along `x`, its hub as far, and its observer's
/// heading 19.3°, built**: a double curve was not joined to its swallowtail point, until it was
/// followed on toward it (`a_double_curve_is_followed_to_where_its_normal_form_holds`).
#[test]
fn a_double_curve_joined_nearer_its_swallowtail_point() {
    held_to(Tumble {centre:[3.08,0.,2.],hub:2.08,heading:19.3,..Tumble::crossed(-1.)},14,13.768085);
}

/// **The forward member seen from 0.6 off its axis, not 0.7071, rolled on to 109°, built**: its trims
/// left no angle of its sheet `−` free for the windows' cuts — refused so until its cuts were read
/// clear of its points alone and crossed its trims (`faces::crossing_windows`, `cut_across`); then a
/// double curve crossing the sheet's half turn fitted short, until a trim fitted short was fitted again
/// held on a line turning smoothly (`Trim::at_held`); then refused at the sewing, as the forward member
/// moved a hair was, until the sheets' nets were stretched across the near miss's line (#1027). 15
/// faces, shared trims within 3e-7 and sheet interiors within the fit tolerance. (16.8400036559 while a far cover's
/// least was `depth::cover`'s reading alone; where that reading's error over the depth's slope
/// passes the tolerance the least is now settled in its basin
/// (`a_far_covers_least_is_settled_in_its_basin`), its trims moved within the tolerance, and it
/// reads 1.9e-7 more, 1.1e-8 of itself. Its depth's Lipschitz floor then made to subtract the
/// cover's `within`, `Depth::bound`, the search halves a few cells more and the trims are traced
/// from other seeds: 16.8400037258, 1.2e-8 less. Two of its faces reach folds of their nets, one of
/// them two folds, and measured from their middles it read 16.8400031971; its faces read as closed
/// polygons of 8192 points a use in their parameters, which no line `G` is gathered from can move,
/// make 16.8400036151, and gathered from a line through the folds it reads 2e-8 of that (#880).)
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, ~11 s")]
fn the_trims_leaving_no_angle_free_is_built() {
    let t = Tumble {height:0.6,roll:[-100.,109.],..Tumble::crossed(1.)};
    // The new interval floors change the seeds and adaptive fit. Check
    // the boundary against the full motion as well as the volume pin.
    let b = built(t,15,16.8400035966,16.840004);
    check_boundary(t,&b);
}

fn check_boundary(t: Tumble,b: &cad_kernel::topo::Brep) {
    use cad_kernel::swept::{rings::Ring,tube::Tube};
    let (tool,path,roll,tol) = t.sweep();
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let depths = crate::swept_tube::mesh_depths(b,&tube,roll,tol);
    assert!(!depths.is_empty());
    // Refinement can sample new points inside a spline sheet. Hold
    // those to the requested sheet fit and keep the tighter trim check.
    for (d,shared) in depths {
        let limit = if shared { 3e-7 } else { 0.1*tol };
        assert!(d.abs() < limit,"mesh vertex at depth {d:e}, limit {limit:e}");
    }
}

/// **The reverse member leaning 52°, not 45°, built: three instants touch a meridian whole**, a
/// collar about each — refused at once while the road charted one.
#[test]
fn three_instants_touch_a_meridian_whole() { held_to(Tumble {lean:52.,..Tumble::crossed(-1.)},19,12.578096); }

/// **The forward member moved 0.1 off its plane, turned 0.6 a radian about a hub at 2.09: a switch
/// whose crossing is not on its trim's partner.**
#[test]
fn a_switch_whose_crossing_is_not_on_its_partner() {
    refused(Tumble {centre:[3.,0.1,2.],hub:2.09,ratio:0.6,..Tumble::crossed(1.)},"a switch whose crossing is not on the trim's partner");
}

/// **A tube 0.3 on a torus moved to (3.2, −0.4, 1.8), turned a radian about a hub at 2.3, its
/// observer heading 33° and the reverse's, rolled from −120°: a trim not joined to its corner**,
/// some 1e-4 off the end pose.
#[test]
fn a_trim_not_joined_to_its_corner() {
    refused(Tumble {centre:[3.2,-0.4,1.8],hub:2.3,tube:0.3,ratio:1.,heading:33.,roll:[-120.,100.],..Tumble::crossed(-1.)},
        "a trim not joined to its corner");
}

/// **A tube 0.2 on a torus at (3.1, 0, 2.07), turned 0.6 a radian about a hub at 1.9, leaning 44°,
/// heading 26°, the observer turning back 0.9 a radian, rolled on to 115.6°: a trim ends beside a
/// corner whose partner is no end pose.**
#[test]
fn a_trim_ends_beside_a_corner_its_partner_no_end_pose() {
    refused(Tumble {centre:[3.1,0.,2.07],hub:1.9,tube:0.2,ratio:0.6,lean:44.,heading:26.,observer:-0.9,
        roll:[-100.,115.6],..Tumble::crossed(-1.)},"beside a corner, its partner no end pose");
}

/// **The reverse member's tube 0.3, its torus at (3, 0, 2.2), its hub at 1.6 and its observer's axis
/// 1.0 off: a switch whose crossing is not on its trim's partner.** It was refused before that by a
/// swallowtail point another instant covers, on no disc within the tolerance; such a point has none
/// now (`a_covered_swallowtail_point_needs_no_disc`).
#[test]
fn a_switch_past_a_covered_swallowtail_point() {
    refused(Tumble {centre:[3.,0.,2.2],hub:1.6,tube:0.3,height:1.,..Tumble::crossed(-1.)},
        "a switch whose crossing is not on the trim's partner");
}

/// **A forward tumble leaning 66°, its observer turning 1.26 a radian, rolled from −100° to 66.31°:
/// the rim switch is resolved but an edge closes on itself.**
#[test]
fn a_window_edge_closes_on_itself_after_the_rim_switch() {
    refused(Tumble {centre:[2.632,0.10799512556957258,2.177758435195769],hub:2.21,tube:0.2231681623486219,
        ratio:0.6725618163473035,lean:66.,heading:21.87742494200873,height:0.73,observer:1.26,roll:[-100.,66.31]},
        "a window's edge closing on itself");
}

/// The tumble swept, built, every face held to the sweep's boundary (`tube::faces::held`, which the
/// tube road reads before it returns), its volume `want` to 1e-9 — and cadrs's (MIT/Apache, its sweep
/// of a solid by the same two turns) `cadrs` to 1e-6.
// The 1e-9 pins record the current spline fit. Adaptive knots change
// the integrated volume slightly even for identical contact sheets.
// Keep the independent reference and boundary checks alongside them.
fn built(t: Tumble,faces: usize,want: f64,cadrs: f64) -> cad_kernel::topo::Brep {
    let clock = std::time::Instant::now();
    let b = t.ring().unwrap_or_else(|e| panic!("{t:?} refused: {e:?}"));
    let (_,_,_,tol) = t.sweep();
    b.check(tol).unwrap();
    let v = cad_kernel::props::volume(&b);
    eprintln!("{t:?} built in {:?}: {} faces, volume {v:.10}",clock.elapsed(),b.faces().len());
    assert_eq!(b.faces().len(),faces);
    assert!((v-want).abs() <= 1e-9,"the volume {v}, pinned {want}");
    assert!((v-cadrs).abs() <= 1e-6,"the volume {v}, cadrs's {cadrs}");
    b
}

/// **A reverse tumble of tube 0.147 turned 0.377 a radian, leaning 58.9°, built by the tube road**:
/// the ring road leaves its boundary open along a sheet's edge, a piece of a torus the boundary
/// beside it (the arrangement's), and the tube road builds what it refuses — 9 faces.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the ring road refuses first, ~25 s")]
fn the_ring_roads_open_boundary_is_built_by_the_tube_road() {
    built(Tumble {centre:[3.23,-0.13,2.26],hub:2.03,tube:0.147,ratio:0.377,lean:58.9,heading:31.8,height:0.82,
        observer:-0.8,roll:[-100.,111.]},9,8.5463430353,8.546343);
}

/// **A reverse tumble seen from its own axis (`height` 0), turned 0.37 a radian about a hub at 1.87,
/// leaning and heading 37°, built by the tube road**: the ring road's contact sheet fits along the roll
/// only to 0.46, and the tube road builds what it refuses. Built first by the tube road at
/// 18.0825371883 — its folded sheet kept 0.15 inside the solid, a pocket beside a fold hanging from
/// the roll's end missed by the depth's search, every check of its own passed — now its depth held
/// to the grid (`tube::seams`'s `unexplained`) and its faces to the boundary (`held`).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the ring road refuses first, ~30 s")]
fn the_ring_roads_short_contact_sheet_is_built_by_the_tube_road() {
    built(Tumble {centre:[3.4,0.,2.2],hub:1.87,ratio:0.37,lean:37.,heading:37.,height:0.,..Tumble::crossed(-1.)},
        9,18.0818505986,18.081851);
}

/// **A forward tumble of tube 0.14 on a torus at (3, 0.4, 2), turned 0.58 a radian about a hub at
/// 2.3, leaning 31°, seen from 1.0 off the observer's axis turning 1.356 a radian, rolled from −122°
/// to 137°: a piece of a torus is the boundary facing behind** (the assembly's, past the road).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, refused after some 19 s")]
fn a_piece_of_a_torus_is_the_boundary_facing_behind() {
    refused(Tumble {centre:[3.,0.4,2.],hub:2.3,tube:0.14,ratio:0.58,lean:31.,height:1.,observer:1.356,roll:[-122.,137.],
        ..Tumble::crossed(1.)},"is the boundary, facing behind");
}

/// **A forward tumble of tube 0.27 on a torus at (2.8, 0, 2.28), turned 0.38 a radian about a hub at
/// 2.232, leaning 24°, heading 10°, seen from 0.95 off the observer's axis turning 0.7 a radian,
/// rolled on to 155.3°, built by the tube road**: the ring road's sheet's pieces end nowhere (the
/// arrangement's), and the tube road builds what it refuses — 10 faces.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the ring road refuses first, ~25 s")]
fn the_ring_roads_pieces_ending_nowhere_are_built_by_the_tube_road() {
    built(Tumble {centre:[2.8,0.,2.28],hub:2.232,tube:0.27,ratio:0.38,lean:24.,heading:10.,height:0.95,observer:0.7,
        roll:[-100.,155.3],..Tumble::crossed(1.)},10,21.4295434119,21.429543);
}

/// brep-bench's `swept/tumbling-torus-near-orthogonal` (`tube` 0.08) and its thick twin (0.16): a
/// torus turned 1.01 of the roll about a vertical line 0.02 from its own axis, seen from a frame
/// turning back the whole roll about a line a degree from square to it, rolled a whole turn either
/// way. Its two end poses stand 3.6° apart about the hub, the torus's centre 1.26e-3 apart: each
/// end torus all but on the other, and the sweep a shell about the surface the core circle sweeps.
fn near_orthogonal(tube: f64) -> Tumble {
    Tumble {centre:[2.02,0.,1.],hub:2.,tube,ratio:1.01,lean:1.,heading:89.,height:0.,observer:1.,roll:[-180.,180.]}
}

/// **A far cover's least is settled in its basin** (`tube::Depth::least`): on the near-orthogonal
/// tumble's sheet `+` at the roll's start, at θ = 0.0320099, the end pose's torus meets the sheet
/// at 8.8e-4 a unit from parallel. `depth::cover` reads the least past the point's own contact to
/// its `within` (the tolerance), and read it at the roll's end, 8.6e-10; the least lies 3.9e-5
/// short of the end, 1.7e-8 deeper. Read so, the rim's zero stood 1.9e-5 off the branch the march
/// follows (the value over its slope), and the march from it stalled under the rounding. Settled in
/// the basin it names, the least is the branch's own: the march's `along` from it reads it again.
#[test]
fn a_far_covers_least_is_settled_in_its_basin() {
    use cad_kernel::swept::depth::Reading;
    use cad_kernel::swept::rings::Ring;
    use cad_kernel::swept::tube::{Chart,Depth,Tube};
    use cad_kernel::zero_set::Field;
    let (tool,path,roll,tol) = near_orthogonal(0.08).sweep();
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let field = Depth {tube:&tube,chart:Chart::Sheet(1.),within:tol,holes:&[]};
    let uv = [0.03200986472189987,roll[0]];
    let Some((_,Reading::Far(read))) = field.reading(uv) else { panic!("no far cover at {uv:?}") };
    let least = field.least(uv).unwrap();
    assert!(least.f < read.depth-1e-8,"the least {:e}, the cover's reading {:e}",least.f,read.depth);
    assert!(least.at.at < roll[1]-1e-5,"the least's instant {} at the roll's end",least.at.at);
    let again = field.along(uv,&least.at).unwrap();
    assert!((again.f-least.f).abs() <= 1e-15,"the branch reads {:e} where the least is {:e}",again.f,least.f);
    // (and its zero along the rim the march's own: within the tolerance of the branch's zero)
    let g = least.grad.unwrap();
    let x = tube.at(Chart::Sheet(1.),uv).unwrap();
    let slope = g[0].abs()/cad_kernel::util::space::norm(x.x_th);
    assert!(least.f.abs()/slope > tol,"the point is off the zero, the test's premise");
}

/// **The depth's bound over a cell holds the depth at every point of it** (`tube::Depth::bound`,
/// its second-order floor and ceiling, `Depth::second_order`): on the near-orthogonal tumble's two
/// sheets beside each end of the roll and on its start pose, where the other end's torus stands a
/// hair from the chart the length of its rim, 448 cells from a ten-thousandth to a fiftieth of a
/// radian across, each bound's floor at or under the far cover's least read at 49 points of the
/// cell (the reading a real depth, so at or above the least) and its ceiling at or above it less
/// the reading's `within`. And the second order clears what the Lipschitz floor cannot: cells whose
/// middle's far cover stands under its reach, held clear of nought — the search's halving to the
/// gap's size, 4 to 6 million certified covers a sheet, was that.
#[test]
fn the_depths_bound_holds_its_cells_beside_a_near_miss() {
    use cad_kernel::swept::depth::Reading;
    use cad_kernel::swept::rings::Ring;
    use cad_kernel::swept::tube::{Chart,Depth,Tube};
    use cad_kernel::zero_set::Field;
    let (tool,path,roll,tol) = near_orthogonal(0.08).sweep();
    let ring = Ring::read(&tool).unwrap();
    let tube = Tube::new(&ring,&path,roll).unwrap();
    let [a,b] = roll;
    let mut seed = 0x2545_F491_4F6C_DD1Du64;
    let mut next = || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; (seed >> 11) as f64/(1u64 << 53) as f64 };
    let (mut read,mut cleared) = (0,0);
    for chart in [Chart::Sheet(1.),Chart::Sheet(-1.),Chart::End(0)] {
        let field = Depth {tube:&tube,chart,within:tol,holes:&[]};
        for k in 0..if let Chart::End(_) = chart { 64 } else { 192 } {
            let w = 1e-4*200f64.powf(next());
            let th = next()*std::f64::consts::TAU;
            let c = match chart {
                // (beside one end of the roll or the other, up to a fiftieth in from it)
                Chart::Sheet(_) => { let t = if k%2 == 0 { a+0.02*next() } else { b-0.02*next()-w }; [[th,th+w],[t.max(a),(t+w).min(b)]] }
                _ => { let p = next()*std::f64::consts::TAU; [[th,th+w],[p,p+w]] }
            };
            let Some(bound) = field.bound(c) else { continue };
            let mid = [0.5*(c[0][0]+c[0][1]),0.5*(c[1][0]+c[1][1])];
            if let Some((_,Reading::Far(cv))) = field.reading(mid) {
                let x = tube.at(chart,mid).unwrap().x;
                let chord = (0..3).flat_map(|i| (0..3).map(move |j| (i,j))).filter_map(|(i,j)|
                    tube.at(chart,[c[0][0]+(c[0][1]-c[0][0])*i as f64/2.,c[1][0]+(c[1][1]-c[1][0])*j as f64/2.]))
                    .map(|p| cad_kernel::util::space::distance(p.x,x)).fold(0.,f64::max);
                if bound.value.lo() > 0. && cv.depth-tol-chord <= 0. { cleared += 1 }
            }
            for i in 0..7 { for j in 0..7 {
                let uv = [c[0][0]+(c[0][1]-c[0][0])*i as f64/6.,c[1][0]+(c[1][1]-c[1][0])*j as f64/6.];
                let Some(v) = field.least(uv) else { continue };
                read += 1;
                assert!(bound.value.lo() <= v.f,"{chart:?} {c:?}: the floor {:e} over the depth {:e} at {uv:?}",bound.value.lo(),v.f);
                assert!(bound.value.hi() >= v.f-tol,"{chart:?} {c:?}: the ceiling {:e} under the depth {:e} at {uv:?}",bound.value.hi(),v.f);
            } }
        }
    }
    eprintln!("{read} depths read in the cells, {cleared} cells cleared the Lipschitz floor would not");
    assert!(read > 4000,"{read} depths read");
    assert!(cleared > 0,"no cell cleared by the second order alone");
}

/// **The near-orthogonal tumble is built by the tube road** (brep-bench's
/// `swept/tumbling-torus-near-orthogonal`): the ring road refuses it ("no cell of the arrangement
/// is swept"), and the tube road builds it once a far cover's least is settled in its basin
/// (`a_far_covers_least_is_settled_in_its_basin`), a trim turning on a radius of 8e-5 within a run
/// a unit long is fitted where it misses (`faces::fitted_graded`), and the end poses' meeting, an
/// arc 2.9e-5 long between a switch and the contact circle, is ended at the vertex each end's role
/// names (`faces::met`). 12 faces, every face held to the sweep's boundary; its volume cadrs's
/// (13.512480187) to 2.1e-8.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the ring road refuses first, ~40 s")]
fn the_near_orthogonal_tumble_is_built_by_the_tube_road() {
    built(near_orthogonal(0.08),12,NEAR_ORTHOGONAL,13.512480187);
}

/// The near-orthogonal tumble's volume as the tube road builds it.
const NEAR_ORTHOGONAL: f64 = 13.5124802079;

/// **The thick near-orthogonal tumble is built by the tube road** (brep-bench's
/// `swept/tumbling-torus-near-orthogonal-thick`, the tube 0.16): the ring road refuses it ("a
/// bspline's pieces do not close"); the tube road builds it as the thin one, and its windows' cuts
/// stand clear of every trim's chords (`faces::windows`), not its points alone — its trim beside
/// the roll's end ran 0.07 of a radian in one chord, the cuts stood inside it, and the faces did
/// not close. 12 faces, every face held to the sweep's boundary; its volume cadrs's (27.0249145939)
/// to 5.4e-7, 2.0e-8 of itself.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the ring road refuses first, ~45 s")]
fn the_thick_near_orthogonal_tumble_is_built_by_the_tube_road() {
    built(near_orthogonal(0.16),12,27.0249151256,27.0249145939);
}

/// Random ring `seed` of the 119 #1729 counts: a tumble drawn within brep-bench's ranges, over a half turn.
fn random_ring(seed: u64) -> Tumble {
    let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15)^0xABCDEF;
    let mut u = |lo: f64,hi: f64| { s ^= s<<13; s ^= s>>7; s ^= s<<17; lo+(hi-lo)*((s>>11) as f64/(1u64<<53) as f64) };
    Tumble {centre:[u(2.,4.),u(-0.5,0.5),u(1.,3.)],hub:u(1.,3.),tube:u(0.15,0.6),ratio:u(0.2,1.),lean:u(20.,70.),
        heading:u(0.,50.),height:u(0.3,1.2),observer:if u(0.,1.)<0.5 {1.} else {-1.},roll:[-90.,90.]}
}

/// **A flap folded inside the solid is caught, and the ring built again without it** (#1804): random
/// ring 51, which the tube road built with part of a sheet 4.9e-3 inside the sweep, `check` passed. The
/// volume did not show it, a flap's two sides passing nearly the same flux (off by 1.6e-6 with it,
/// 1.3e-6 without), nor did a 4 × 4 grid a face held to `1e-4` of the solid's size. The sheets'
/// cuspidal edges, read against the moving tool (`faces::held`), catch it.
#[test]
fn a_flap_folded_inside_the_solid_is_caught_and_built_again() {
    use cad_kernel::swept::closed::Unbuilt;
    use cad_kernel::swept::tube::{Tube,faces};
    let t = random_ring(51);
    let (tool,path,roll,tol) = t.sweep();
    let ring = cad_kernel::swept::rings::Ring::read(&tool).unwrap();
    let tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    let wrong = faces::solid(&tube,tol).unwrap();
    wrong.check(tol).unwrap();
    assert!(matches!(faces::held(&tube,&wrong,tol),Err(Unbuilt::Wrong {held:true,..})),"the flap caught");
    let b = t.ring().unwrap();
    assert_eq!((wrong.faces().len(),b.faces().len()),(8,9));
    let v = cad_kernel::props::volume(&b);
    assert!((v-58.467572).abs() <= 2e-6,"the volume {v}, read with no kernel 58.467572");
}

/// **A tube road's build that keeps a sheet inside the solid is caught, and built again right**
/// (`tube::faces::held`, `Tube::completed`): the tumble seen from its own axis, read by the tube road
/// alone — its sheet `+` folds from the roll's end back to it, and a pocket beside the fold (covered
/// by the end pose on one side, by an instant near its own on the other) lies inside cells the
/// depth's bound cleared by nine readings, none of them covered: the search traced nothing on the
/// sheet and the folded sheet was kept, every check of the solid's own passed (volume 18.0825371883).
/// Its faces read against the sweep, one stands 0.15 inside it and the build is refused there; built
/// again with each chart's depth held to the grid at the feature (the crossings no piece crosses
/// seeding the trace), every face is on the boundary, the volume cadrs's to 1e-6.
#[test]
fn a_tube_road_build_keeping_a_sheet_inside_is_caught_and_built_again() {
    use cad_kernel::swept::closed::Unbuilt;
    use cad_kernel::swept::tube::{Tube,faces};
    let t = Tumble {centre:[3.4,0.,2.2],hub:1.87,ratio:0.37,lean:37.,heading:37.,height:0.,..Tumble::crossed(-1.)};
    let (tool,path,roll,tol) = t.sweep();
    let ring = cad_kernel::swept::rings::Ring::read(&tool).unwrap();
    let mut tube = Tube::pinched(&ring,&path,roll,tol,0.25*ring.thickness).unwrap();
    let wrong = faces::solid(&tube,tol).unwrap();
    wrong.check(tol).unwrap();
    assert!(matches!(faces::held(&tube,&wrong,tol),Err(Unbuilt::Wrong {held:true,..})),"a face inside the sweep caught");
    tube.completed = true;
    let b = faces::solid(&tube,tol).unwrap();
    faces::held(&tube,&b,tol).unwrap();
    let v = cad_kernel::props::volume(&b);
    assert!((v-18.0818505986).abs() <= 1e-9,"the volume {v}, pinned 18.0818505986");
    assert!((v-18.081851).abs() <= 1e-6,"the volume {v}, cadrs's 18.081851");
}

/// **The fuzzed tumbles: each built right or refused by name, none wrong** (step 6 of
/// `docs/tube-trims-by-membership.md`): the crossed members' ten numbers jittered by a seed — the
/// 52 tumbles the fuzz read, at a twentieth, a tenth, three tenths and the whole of its ranges —
/// each swept as the runner sweeps it. A refusal is a refusal; a panic fails; a build is checked and
/// its point location read against the exact sweep (a point is in it where some instant of the roll
/// holds it within the tube: the tool's distance over the roll sampled and each least refined) at
/// 400 points of its box, none misplaced past a 250th of the tube. The count built only rises: 12 of
/// the 52 when the fuzz was read.
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, 52 sweeps built or refused, ~20 min")]
fn the_fuzzed_tumbles_are_built_right_or_refused_by_name() {
    use cad_kernel::query::{Located,Place};
    // (the fuzz's generator: a xorshift from the seed, each number jittered by `scale` of its range)
    struct Draw(u64);
    impl Draw {
        fn next(&mut self) -> f64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 11) as f64/(1u64 << 53) as f64 }
        fn range(&mut self,a: f64,b: f64) -> f64 { a+(b-a)*self.next() }
    }
    let fuzzed = |seed: u64,scale: f64| -> Tumble {
        let mut r = Draw(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        for _ in 0..8 { r.next(); }
        let sign = if r.next() < 0.5 { 1. } else { -1. };
        let b = Tumble::crossed(sign);
        let mut j = |x: f64,w: f64| x+scale*r.range(-w,w);
        let half = j(100.,50.);
        let skew = j(0.,20.);
        Tumble {centre:[j(b.centre[0],0.4),j(b.centre[1],0.4),j(b.centre[2],0.4)],hub:j(b.hub,0.5),tube:j(b.tube,0.1).max(0.02),
            ratio:j(b.ratio,0.35),lean:j(b.lean,25.),heading:j(b.heading,20.),height:j(b.height,0.3),observer:sign*j(1.,0.4),
            roll:[-half+skew,half+skew]}
    };
    let mut runs: Vec<(u64,f64)> = Vec::new();
    for sc in [0.05,0.1] { runs.extend((201..=208).map(|s| (s,sc))) }
    runs.extend((1..=12).map(|s| (s,0.3)));
    runs.extend((101..=124).map(|s| (s,1.)));
    let (mut built,mut refused) = (0,0);
    for (seed,scale) in runs {
        let t = fuzzed(seed,scale);
        let clock = std::time::Instant::now();
        let b = match std::panic::catch_unwind(|| t.ring()) {
            Err(_) => panic!("seed {seed} at {scale}: {t:?} panicked"),
            Ok(Err(e)) => { refused += 1; eprintln!("seed {seed} at {scale}: refused in {:?}: {e:?}",clock.elapsed()); continue }
            Ok(Ok(b)) => b,
        };
        let (_,path,roll,tol) = t.sweep();
        b.check(tol).unwrap_or_else(|e| panic!("seed {seed} at {scale}: {t:?} built, not checked: {e:?}"));
        // the exact sweep's depth at `p`: the tool's distance over the roll, each least refined
        let depth = |p: [f64;3]| -> f64 {
            let at = |s: f64| -> f64 {
                let Ok(m) = path.at(s) else { return f64::INFINITY };
                let q = m.inverse().point(p);
                let (x,y,z) = (q[0]-t.centre[0],q[1]-t.centre[1],q[2]-t.centre[2]);
                (x.hypot(y)-1.).hypot(z)-t.tube
            };
            let [a,z] = roll;
            const N: usize = 400;
            let h = (z-a)/N as f64;
            let vals: Vec<f64> = (0..=N).map(|k| at(a+h*k as f64)).collect();
            let mut best = vals.iter().copied().fold(f64::INFINITY,f64::min);
            for k in 0..=N {
                let (l,r) = (if k > 0 { vals[k-1] } else { f64::INFINITY },if k < N { vals[k+1] } else { f64::INFINITY });
                if vals[k] <= l && vals[k] <= r && vals[k] < best+0.2 {
                    let (mut lo,mut hi) = ((a+h*(k as f64-1.)).max(a),(a+h*(k as f64+1.)).min(z));
                    for _ in 0..60 { let (m1,m2) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.); if at(m1) < at(m2) { hi = m2 } else { lo = m1 } }
                    best = best.min(at(0.5*(lo+hi)));
                }
            }
            best
        };
        let (lo,hi) = b.bounds();
        let located = Located::new(&b,tol);
        let mut draw = Draw(seed ^ 0xDEAD_BEEF_1234_5678);
        let bar = t.tube/250.;
        let points: Vec<[f64;3]> = (0..400).map(|_| std::array::from_fn(|k| draw.range(lo[k],hi[k]))).collect();
        let wrong = cad_kernel::util::par::map(&points,|&p| {
            let d = depth(p);
            if d.abs() <= bar { return None }
            let placed = located.solid_place(p);
            (!matches!((placed,d < 0.),(Place::In,true) | (Place::Out,false))).then_some((p,d,placed))
        });
        if let Some((p,d,placed)) = wrong.into_iter().flatten().next() {
            panic!("seed {seed} at {scale}: {t:?} built wrong: {p:?} placed {placed:?}, its depth in the sweep {d:e}")
        }
        built += 1;
        eprintln!("seed {seed} at {scale}: built in {:?}, {} faces, every point placed",clock.elapsed(),b.faces().len());
    }
    eprintln!("the fuzzed tumbles: {built} built, {refused} refused");
    assert!(built >= 12,"{built} built, fewer than the 12 the fuzz read");
}

/// **#880's random rings**: ring `seed` of a family drawn over the whole of its ranges — the torus's
/// centre, the hub, the tube (0.15 to 0.6), the two turns' ratio and the observer's lean, heading,
/// height and sense — over ±90°. The tests below name the ring each cause was found on.
fn random_ring(seed: u64) -> Tumble {
    let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xABCDEF;
    let mut u = |lo: f64,hi: f64| { s ^= s << 13; s ^= s >> 7; s ^= s << 17; lo+(hi-lo)*((s >> 11) as f64/(1u64 << 53) as f64) };
    Tumble {centre:[u(2.,4.),u(-0.5,0.5),u(1.,3.)],hub:u(1.,3.),tube:u(0.15,0.6),ratio:u(0.2,1.),lean:u(20.,70.),
        heading:u(0.,50.),height:u(0.3,1.2),observer:if u(0.,1.) < 0.5 { 1. } else { -1. },roll:[-90.,90.]}
}

/// Random ring `seed` built and held to the exact sweep (`held_to`).
fn ring_built(seed: u64,faces: usize,reference: f64) { held_to(random_ring(seed),faces,reference) }

/// The tumble built, checked and meshed, its volume `reference` to 1e-6 of itself: `reference` read
/// with no kernel, the tool's least distance over the roll searched at the cells of an octree, a cell
/// it crosses cut by the plane there, two depths of it extrapolated.
fn held_to(t: Tumble,faces: usize,reference: f64) {
    let b = t.ring().unwrap_or_else(|e| panic!("{t:?} refused: {e:?}"));
    b.check(t.tube/50_000.).unwrap();
    let v = cad_kernel::props::volume(&b);
    eprintln!("{} faces, volume {v:.10}, the exact sweep's {reference}",b.faces().len());
    assert_eq!(b.faces().len(),faces);
    assert!((v/reference-1.).abs() <= 1e-6,"{t:?}: the volume {v}, the exact sweep's {reference}");
    // (a loop that crosses itself passes `check`: its mesh does not close)
    cad_kernel::mesh::mesh(&b,1e-2,0.3).unwrap_or_else(|e| panic!("{t:?}: no mesh: {e}"));
}

/// **Two instants each touching a meridian whole, built**: a collar about each, its rim an edge of
/// its own (`Tube::pinches`) — refused as "instants touch a meridian whole, not one".
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, ~13 s")]
fn two_instants_touching_a_meridian_whole_are_built() { ring_built(13,22,22.890845); }

/// **A double curve followed on toward its swallowtail point**: from the disc's rim, 0.043 off the
/// point, the normal form stands 2.2e-5 off the curve, twice the tolerance; followed nearer it holds.
#[test]
fn a_double_curve_is_followed_to_where_its_normal_form_holds() { ring_built(14,17,25.483052); }

/// **An arc 1e-4 long beside a swallowtail point sewn as the edge its builder gave twice**
/// (`sew`'s `pair_shared`), not cut against the rim it leaves: three faces met along it.
#[test]
fn an_arc_given_twice_is_sewn_as_one_edge() { ring_built(15,15,24.376134); }

/// **A swallowtail point covered deeper than the tolerance bounds nothing** and has no disc: it was
/// refused as within the tolerance on none.
#[test]
fn a_covered_swallowtail_point_needs_no_disc() { ring_built(21,19,14.987638); }

/// **A cut from a swallowtail point goes the way that crosses neither of its own leaves**, where the
/// kernel runs all but along the roll.
#[test]
fn a_swallowtail_points_cut_crosses_neither_leaf() { ring_built(111,15,19.117666); }

/// **Three walls through one point, none at its rim** (`faces::triple`): what covers the sheet jumps
/// from the end pose to an instant far from the roll's end. Every switch was looked for on a rim, and
/// this one refused, "its rim crossing not settled".
#[test]
fn three_walls_meet_where_a_cover_jumps() { ring_built(0,17,35.446051); }

/// **The two end poses and a sheet through one point**: the sheet's cover passes from the one pose to
/// the other, refused as "the end poses' meeting, not yet read".
#[test]
fn a_cover_passes_from_one_end_pose_to_the_other() { ring_built(83,13,23.599434); }

/// **A double curve found on one of its preimages is traced on the other** (`faces::unread`): a run
/// between a pinch's rim and the roll's that the sheet's own search missed.
#[test]
fn a_double_curve_is_traced_on_both_its_preimages() { ring_built(58,12,36.198425); }

/// **A short run going on from another's end is the rest of it** (`faces::merged`): three points past
/// the trace's cut at `θ = π`, each within the band of the run's last, were dropped as that run again.
#[test]
fn a_run_goes_on_past_the_traces_cut() { ring_built(47,14,41.811056); }

/// **A run leaving a trace at `θ = 0` goes on at `2π`** (`tube::round`): it was handed on across `π`
/// and never across the turn's start.
#[test]
fn a_run_goes_on_across_the_turns_start() { ring_built(73,15,19.973348); }

/// **A cut that can only cross a pinch's rim is refused by name**: built, a face's loop crossed
/// itself and the solid stood 3.4e-6 short of its volume, every check of its faces and edges passed.
#[test]
fn a_cut_across_a_pinchs_rim_is_refused() { refused(random_ring(96),"crosses its own double curve or a pinch's rim"); }

/// **A face whose boundary shrinks to a point along the sheet's kernel is measured whole**: beside a
/// swallowtail point an arc shorter in space than the tolerance is sewn a degenerate edge, and its
/// curve in the face's parameters, no straight line, was left out of the face's flux — two right
/// solids measured 3.7e-5 and 8.8e-5 of themselves too large (`props`' `integrated`).
#[test]
fn a_degenerate_edge_drawn_by_a_curve_is_measured() {
    ring_built(42,22,9.879242);
    ring_built(76,22,10.142179);
}
