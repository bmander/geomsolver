//! **A thread hobbing a wheel** (`brep::swept::generated`): a worm's thread turned about its own
//! axis while the wheel turns, read as a rack slid along that axis, each point of its faces touching
//! the sweep's boundary at one instant in closed form; one tooth space's sheets trimmed within its
//! sector of the wheel by membership, judged, cut from the blank's sector and patterned round.
use crate::swept_rings::polygon;
use cad_kernel::build::{disc,kept,prism,screwed};
use cad_kernel::geom::Rigid;
use cad_kernel::topo::Brep;
use cad_kernel::trajectory::{Screw,Trajectory};
use cad_kernel::util::space::{add,cross,scale,unit};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

type V = [f64;3];

/// brep-bench's worm (`swept/worm-wheel-hobbed-by-its-worm`): its thread on the line through `at`
/// along x from x = `from` to `to` — a single start of lead 2π, its axial section the trapezoid π
/// wide at radius 10 from radius 7.5 to 12.5, its flanks 20° from square to the axis — built about
/// z, screwed a turn past each end and cut off there, then laid along x.
pub(crate) fn worm_thread(at: V,from: f64,to: f64) -> Brep {
    let w = |r: f64| FRAC_PI_2-(r-10.)*20f64.to_radians().tan();
    let z0 = -TAU*((-from/TAU).ceil()+1.)-FRAC_PI_2;
    let section = polygon(&[[7.5,0.,z0-w(7.5)],[12.5,0.,z0-w(12.5)],[12.5,0.,z0+w(12.5)],[7.5,0.,z0+w(7.5)]]);
    let turns = ((to-z0)/TAU).ceil()+1.;
    let thread = screwed(&section,[0.;3],[0.,0.,1.],TAU*turns,TAU*turns).unwrap();
    let thread = kept(&thread,[0.,0.,from],[0.,0.,1.],0.).unwrap();
    let thread = kept(&thread,[0.,0.,to],[0.,0.,-1.],0.).unwrap();
    thread.moved(&Rigid::turn([0.;3],[0.,1.,0.],FRAC_PI_2).then(&Rigid {t:at,..Rigid::identity()}))
}

/// The worm turning at 1 about its axis through `at` along x, seen from the wheel turning at 1/30
/// about z.
pub(crate) fn in_mesh(at: V) -> Trajectory {
    let worm = Trajectory::Twist(Screw {origin:at,axis:[1.,0.,0.],ratio:1.,advance:0.});
    let wheel = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    Trajectory::Relative {source:Box::new(worm),observer:Box::new(wheel)}
}

/// The worm wheel's blank: the disc of radius 32 about z from z = −6 to 6.
fn wheel() -> Brep { prism(&disc([0.,0.,-6.],[0.,0.,1.],32.),0.,12.).unwrap() }

/// The roll: thirty turns of the worm, one of the wheel.
const ROLL: [f64;2] = [0.,60.*PI];

/// The cylinder just past the wheel the road reads within.
fn reach() -> cad_kernel::swept::trim::Reach {
    cad_kernel::swept::trim::Reach::Turned {o:[0.;3],z:[0.,0.,1.],inner:0.,r:32.1,span:[-6.1,6.1],lean:[0.;2]}
}

/// **Each sheet of a tooth space lies on the worm wheel's boundary**: one candidate — the worm's two
/// flanks', its two crest corners' and its crest's sheets, sharing their rails — read within one
/// sector a pitch wide, and at a point of each sheet within the wheel (its nearest the mid-plane),
/// the sweep's own membership (the thread turned by the two turns over the whole roll, by branch
/// and bound, meshed as the build meshes it) differs four of its sags to either side.
#[test]
fn each_sheet_of_a_tooth_space_lies_on_the_worm_wheels_boundary() {
    use cad_kernel::swept::member::{Solid,Swept};
    let at = [0.,40.,0.];
    let (thread,path) = (worm_thread(at,-20.,20.),in_mesh(at));
    let tol = cad_kernel::geom::tolerance(wheel().size());
    let found = cad_kernel::swept::generated::candidates(&thread,&path,ROLL,&reach(),tol).unwrap_or_else(|u| panic!("{u:?}"))
        .expect("the worm's thread is the rack's road's");
    let (sector,count) = found.sector.expect("one tooth space within a sector");
    assert_eq!(count,30);
    let cad_kernel::swept::trim::Reach::Sector {pitch,..} = sector else { panic!("{sector:?} no sector") };
    assert!((pitch-TAU/30.).abs() <= 1e-15);
    let [candidate] = &found.candidates[..] else { panic!("{} candidates for one copy",found.candidates.len()) };
    assert_eq!(candidate.faces().len(),5,"the flanks, the crest corners and the crest");
    let solid = Solid::new(&thread,0.01,1.).unwrap();
    let swept = Swept::new(&solid,&path,ROLL);
    let hair = 4.*solid.sag;
    // (one point a sheet, the nearest its middle within the wheel: each read is the whole roll's)
    for face in candidate.faces() {
        let cad_kernel::geom::Surface::BSpline(_,net) = &face.surface else { panic!("a sheet no net") };
        let [[u0,u1],[v0,v1]] = net.domain();
        let grid = (0..=8).flat_map(|i| (0..=32).map(move |j| (i,j)));
        let within = grid.map(|(i,j)| face.surface.d1([u0+(u1-u0)*(0.05+0.9*i as f64/8.),v0+(v1-v0)*j as f64/32.]))
            .filter(|(p,..)| p[0].hypot(p[1]) <= 31.5 && p[2].abs() <= 5.5)
            .min_by(|a,b| a.0[2].abs().total_cmp(&b.0[2].abs()));
        let Some((p,pu,pv)) = within else { panic!("{} has no point within the wheel",face.name) };
        let n = unit(cross(pu,pv));
        let (a,b) = (swept.member(add(p,scale(n,hair))),swept.member(add(p,scale(n,-hair))));
        assert!(matches!((&a,&b),(Ok(true),Ok(false)) | (Ok(false),Ok(true))),"{}'s point {p:?} reads {a:?} and {b:?} a hair either side",face.name);
    }
}

/// **A tooth space's sheets are charted by the wheel's slices, on sites halved only where they
/// miss** (`generated::Slices`, `refined`): over the screw's turn a flank bends hardest at the ends
/// of the window, and a grid doubled all over until those ends fit carried 65 × 257 poles a flank
/// and 9 × 257 a crest and its corners, 40 000 in all (108 MB of STEP for the wheel), and halved
/// where it misses 28 × 73 and 9 × 73, 6 000; over the slices of the wheel, a flank cut off where
/// each slice leaves the reach, the five hold within the same quarter of the tolerance on 23 × 45,
/// 8 × 45 and 6 × 45, some 3 000.
#[test]
fn a_tooth_spaces_sheets_are_charted_by_slices_on_sites_halved_where_they_miss() {
    let at = [0.,40.,0.];
    let tol = cad_kernel::geom::tolerance(wheel().size());
    let found = cad_kernel::swept::generated::candidates(&worm_thread(at,-20.,20.),&in_mesh(at),ROLL,&reach(),tol)
        .unwrap_or_else(|u| panic!("{u:?}")).expect("the worm's thread is the rack's road's");
    let [candidate] = &found.candidates[..] else { panic!("{} candidates for one copy",found.candidates.len()) };
    let poles: Vec<[usize;2]> = candidate.faces().iter().map(|f| match &f.surface {
        cad_kernel::geom::Surface::BSpline(_,net) => [net.poles.len(),net.poles[0].len()],
        s => panic!("a sheet no net: {}",s.kind()),
    }).collect();
    let all: usize = poles.iter().map(|p| p[0]*p[1]).sum();
    assert!(all <= 4000,"the tooth space's sheets on {poles:?}, {all} poles");
}

/// **A thread whose ends come within the wheel's reach is no rack's**: the worm cut off at x = ±10,
/// where the wheel reaches 16.6 along its axis, sweeps what its ends do too, which no slid endless
/// thread does; the road leaves it to the others.
#[test]
fn a_thread_whose_ends_reach_the_wheel_is_left_to_the_other_roads() {
    let at = [0.,40.,0.];
    let tol = cad_kernel::geom::tolerance(wheel().size());
    let found = cad_kernel::swept::generated::candidates(&worm_thread(at,-10.,10.),&in_mesh(at),ROLL,&reach(),tol).unwrap();
    assert!(found.is_none());
    // and a roll that is no whole turn of the wheel: its end poses would bound the sweep
    let found = cad_kernel::swept::generated::candidates(&worm_thread(at,-20.,20.),&in_mesh(at),[0.,59.*PI],&reach(),tol).unwrap();
    assert!(found.is_none());
}

/// **The worm wheel hobbed whole by its worm** (brep-bench `swept/worm-wheel-hobbed-by-its-worm`):
/// its thirty tooth spaces, one built and patterned, held to the volume and area cadrs builds,
/// within 1.8e-9 and 3.1e-9 (34429.34922122754 and 10356.511065918847), at a hundred-millionth; 182
/// faces, cadrs's count.
#[test]
fn the_worm_wheel_is_hobbed_whole_by_its_worm() {
    let at = [0.,40.,0.];
    let blank = wheel();
    let tol = cad_kernel::geom::tolerance(blank.size());
    let cut = cad_kernel::graph::cut_from(&blank,&worm_thread(at,-20.,20.),&in_mesh(at),ROLL,0.01,tol)
        .unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tol).unwrap();
    assert_eq!(cut.faces().len(),182);
    let v = cad_kernel::props::volume(&cut);
    let a: f64 = cut.faces().iter().map(|f| cad_kernel::props::area(&cut,f)).sum();
    assert!((v/34429.34922122754-1.).abs() <= 1e-8,"the wheel's volume {v} against cadrs's 34429.34922122754");
    assert!((a/10356.511065918847-1.).abs() <= 1e-8,"its surface {a} against cadrs's 10356.511065918847");
}

/// brep-bench's helicon face gear's blank (`swept/helicon-face-gear-hobbed-by-its-worm`): the ring
/// about z between radii 40 and 52, from z = −6 to 2.
fn face_gear() -> Brep {
    let up = [0.,0.,1.];
    let outer = prism(&disc([0.,0.,-6.],up,52.),0.,8.).unwrap();
    let bore = prism(&disc([0.,0.,-7.],up,40.),0.,10.).unwrap();
    cad_kernel::boolean::combined(&outer,&bore,cad_kernel::boolean::Op::Cut,0.).unwrap()
}

/// **A face gear's worm is the rack's within the ring it cuts, charted by its stations where the
/// turn does not chart it** (the helicon: the worm wheel's worm through (0, 30, 10) along x, from
/// x = 0 — the plane through the gear's axis — to 52, over the ring's face): read within the whole
/// cylinder the ring stands in, the worm's end at x = 0 is in the reach and the road leaves it to
/// the others; read within the ring, the stretch of the worm's band in it beside x = 0 lies wholly
/// past that end, so the road takes it. Over the screw's turn a flank has points whose normal is
/// square to the motion's change over the roll, which touch at no instant, and the crest's lowest
/// line touches at every instant; at a station `n · V` is a wave of the turn, and its roots chart the
/// run — the flank, the crest corner's fan, the crest (the tooth space's flat floor where its lowest
/// line slides along itself) and the other corner's fan, cut where it leaves the ring's top. A
/// tooth space spans more than two pitches of the ring, its teeth come to a point, so the sector a
/// pitch wide about one is trimmed with the copies either side that reach into it: three, the next
/// a sixth of a pitch clear.
#[test]
fn a_face_gears_worm_is_the_racks_within_its_ring_charted_by_its_stations() {
    use cad_kernel::swept::trim::Reach;
    let at = [0.,30.,10.];
    let (thread,path) = (worm_thread(at,0.,52.),in_mesh(at));
    let tol = cad_kernel::geom::tolerance(face_gear().size());
    let (z,span) = ([0.,0.,1.],[-6.03,2.03]);
    let whole = Reach::Turned {o:[0.;3],z,inner:0.,r:52.16,span,lean:[0.;2]};
    assert!(cad_kernel::swept::generated::candidates(&thread,&path,ROLL,&whole,tol).unwrap().is_none());
    let ring = Reach::Turned {o:[0.;3],z,inner:39.87,r:52.16,span,lean:[0.;2]};
    let found = cad_kernel::swept::generated::candidates(&thread,&path,ROLL,&ring,tol)
        .unwrap_or_else(|u| panic!("refused: {u:?}")).expect("the rack's road");
    let Some((Reach::Sector {pitch,..},30)) = found.sector else { panic!("no sector of thirty: {:?}",found.sector) };
    assert!((pitch-TAU/30.).abs() < 1e-12);
    assert_eq!(found.candidates.len(),3,"the copies reaching into the sector");
    for c in &found.candidates { assert_eq!(c.faces().len(),4,"a flank, a fan, the crest and a fan") }
}

/// **The helicon face gear hobbed whole by its worm** (brep-bench
/// `swept/helicon-face-gear-hobbed-by-its-worm`): the rack's road charted by the thread's stations
/// (`a_face_gears_worm_is_the_racks_within_its_ring_charted_by_its_stations`), held to the volume
/// cadrs builds, 18610.42262365402 (area 13235.171671251415), which a Monte Carlo of the definition
/// meets within its error: a point of the ring removed iff some t in [0, 60π] puts it in the thread,
/// the search over t marched by steps its violation over a bound on its rate allows, so no t is
/// skipped; nine replicas of a million points jittered on a grid over the ring's top 4.5 (the
/// worm's crest never lower), 18610.72 ± 0.46 (cadrs's 1.6e-5 from it, 0.7 of its error). Thirty
/// tooth spaces of eleven faces, the ring's top, bottom and bore.
#[test]
fn the_helicon_face_gear_is_hobbed_whole_by_its_worm() {
    let at = [0.,30.,10.];
    let blank = face_gear();
    let tol = cad_kernel::geom::tolerance(blank.size());
    let cut = cad_kernel::graph::cut_from(&blank,&worm_thread(at,0.,52.),&in_mesh(at),ROLL,0.01,tol)
        .unwrap_or_else(|u| panic!("{u:?}"));
    cut.check(tol).unwrap();
    let v = cad_kernel::props::volume(&cut);
    assert!((v/18610.42262365402-1.).abs() <= 1e-6,"the gear's volume {v} against cadrs's 18610.42262365402");
    assert_eq!(cut.faces().len(),333,"thirty tooth spaces of eleven faces, the ring's top, bottom and bore");
}

/// **The helicon's definition, read point by point** (the reference its gate is held to): whether
/// the point of the ring at radius `rho`, angle `a` about z and height `z` is removed — some t in
/// [0, 60π] puts it in the thread. The gear turned by t/30 brings it to `q` in the worm's frame;
/// it is in the thread turned by t where 0 ≤ x ≤ 52, 7.5 ≤ r ≤ 12.5 and |ξ| ≤ π/2 − (r − 10) tan 20°,
/// ξ = x − θ + t wrapped to [−π, π). The search over t steps by the worst violation over a bound on
/// its rate, so no t is skipped: `q` moves at `ρ/30`, ξ at most `1 + v + v/r` (each step at most
/// `CAP`, so r stays above `r − v·CAP`), the flank's bound at `v tan 20°`.
fn helicon_removed(rho: f64,a: f64,z: f64) -> bool {
    const CAP: f64 = 0.5;
    let t20 = 20f64.to_radians().tan();
    let v = rho/30.;
    let mut t = 0.;
    while t <= 60.*PI {
        let al = a+t/30.;
        let (x,dy,dz) = (rho*al.cos(),rho*al.sin()-30.,z-10.);
        let r = dy.hypot(dz);
        // (the worst of the slab's and the band's violations, each with its rate)
        let (mut e,mut k) = (-x,v);
        for (f,rate) in [(x-52.,v),((r-10.).abs()-2.5,v)] { if f > e { (e,k) = (f,rate) } }
        if e <= 0. {
            let mut xi = (x-dz.atan2(dy)+t).rem_euclid(TAU);
            if xi >= PI { xi -= TAU }
            e = xi.abs()-(FRAC_PI_2-(r-10.)*t20);
            if e <= 0. { return true }
            k = 1.+v+v/(r-v*CAP)+t20*v;
        }
        t += (e/k).min(CAP).max(1e-12);
    }
    false
}

/// A point of a jittered `n`-per-side grid over the ring between radii 40 and 52 (even in area),
/// one tooth's pitch of angle and the heights `zs`, cell `(i, j, l)`, jittered by a fixed draw.
fn ring_point(n: usize,(i,j,l): (usize,usize,usize),zs: [f64;2],draw: &mut u64) -> (f64,f64,f64) {
    let mut next = || { *draw ^= *draw << 13; *draw ^= *draw >> 7; *draw ^= *draw << 17; (*draw >> 11) as f64/(1u64 << 53) as f64 };
    let c = n as f64;
    let rho = (1600.+(i as f64+next())/c*1104.).sqrt();
    let a = (j as f64+next())/c*TAU/30.;
    (rho,a,zs[0]+(l as f64+next())/c*(zs[1]-zs[0]))
}

/// **The helicon's tooth spaces have flat floors where the worm is lowest** — what the rack's road
/// over the screw's turn does not read, and its stations do (a root of the crest's wave like any
/// other): the worm's crest at its lowest line (z = −2.5) has its normal square to every velocity
/// of the motion, so `n · V` vanishes there at every instant — those points touch at every instant,
/// not once — and the line sliding along itself sweeps a plane. A hair above it a
/// fifth of the ring is gone already (21 %, read on a grid of the ring at z = −2.4999); a hair
/// below it nothing ever is. In the worm wheel that line stands at ±12.5 from the mid-plane,
/// outside the wheel.
#[test]
fn the_helicon_tooth_spaces_have_flat_floors_where_the_worm_is_lowest() {
    let mut draw = 0x9E3779B97F4A7C15u64;
    let n = 120;
    let hits = (0..n).flat_map(|i| (0..n).map(move |j| (i,j,0)))
        .filter(|&cell| { let (rho,a,_) = ring_point(n,cell,[0.,1.],&mut draw); helicon_removed(rho,a,-2.4999) }).count();
    let share = hits as f64/(n*n) as f64;
    assert!(share > 0.15 && share < 0.3,"{share} of the ring removed a hair above the worm's lowest point");
    let (rho,a) = (46.,0.1);
    assert!(!(0..64).any(|k| helicon_removed(rho,a+k as f64*TAU/30./64.,-2.5001)),"removed below the worm");
}

/// **The helicon's volume, made apart from the build** (the gate's reference): the ring less a
/// jittered grid's share of the points the definition removes (`helicon_removed`) over its top 4.5,
/// the worm never lower — 18610.72 ± 0.46 over nine replicas of a million points (geomsolver
/// #880); one replica of 64³ here, held to cadrs's 18610.42262365402 within its spread (a replica
/// of a million spreads 1.4).
#[test]
#[cfg_attr(not(feature = "slow"),ignore = "slow tier, the definition read at 262 144 points")]
fn the_helicons_volume_by_its_definition_is_cadrss() {
    let n = 64;
    let mut draw = 0x2545F4914F6CDD1Du64;
    let cells: Vec<(usize,usize,usize)> = (0..n).flat_map(|i| (0..n).flat_map(move |j| (0..n).map(move |l| (i,j,l)))).collect();
    let hits = cells.iter().filter(|&&cell| { let (rho,a,z) = ring_point(n,cell,[-2.5,2.],&mut draw); helicon_removed(rho,a,z) }).count();
    let ring = PI*(52f64*52.-40.*40.);
    let v = ring*8.-ring*4.5*hits as f64/cells.len() as f64;
    assert!((v-18610.42262365402).abs() <= 25.,"the definition's volume {v} against cadrs's 18610.42262365402");
}
