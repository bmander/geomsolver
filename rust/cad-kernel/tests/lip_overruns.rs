//! **A ball whose contact runs off its face across a sharp edge beside the run** (brep-bench's
//! benchy, its well's floor rounded under the hawse pipes' mouths): a block's bottom edge is
//! rounded by a ball whose touch on the wall reaches up past where a boss, standing out of the
//! wall, leaves the wall a strip narrower than the touch.  Over that stretch the ball touches no
//! face of the wall: it rolls on the floor and against the boss's lip, the circle the wall and the
//! boss's cylinder meet in, its centre the ball's radius from that circle.
use crate::common::rounds::{composite,gauss_legendre};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,kept,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::tolerance;
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

/// The ball rounding the bottom edge.
pub(crate) const R: f64 = 1.;
/// The boss: its radius, and the height of its bottom over the floor, less than the ball's touch
/// `R` on the wall; its axis is `x` at `y = 0`, `z = H + RB`.
const RB: f64 = 2.;
const H: f64 = 0.5;
/// How far along `y` the block runs each way.
pub(crate) const HALF: f64 = 6.;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The block `x ≤ 0`, `z ≥ 0`, and the boss standing out of its wall `x = 0`.
pub(crate) fn bossed() -> Brep {
    let body = block([-6.,-HALF,0.],[0.,HALF,6.]).unwrap();
    let boss = prism(&disc([-3.,0.,H+RB],[1.,0.,0.],RB),0.,7.).unwrap();
    named(combined(&body,&boss,Op::Union,0.).unwrap())
}

/// How far the point `(y, R)` of the wall's plane is from the boss's axis.
fn rho(y: f64) -> f64 { y.hypot(R-H-RB) }

/// Where the ball's touch on the wall, `R` up, reaches the lip: `±y*`.
fn crossing() -> f64 { (RB*RB-(H+RB-R).powi(2)).sqrt() }

/// The ball's centre's `x` over `y`: `−R` off the wall; over the stretch, `R` from the lip, the
/// circle `RB` round the axis in `x = 0` — `x² + (RB − ρ)² = R²`.
fn depth(y: f64) -> f64 {
    let rho = rho(y);
    if rho >= RB { -R } else { -(R*R-(RB-rho).powi(2)).sqrt() }
}

/// How far `p` is from the lip.
fn off_lip(p: [f64;3]) -> f64 { p[0].hypot(p[1].hypot(p[2]-H-RB)-RB) }

/// The balls' reach toward the wall at `(y, z)`: the most `x` of any ball's there, a scan for it
/// then golden sections about it.
fn reach(y: f64,z: f64) -> f64 {
    let h = R*R-(z-R).powi(2);
    let w = h.max(0.).sqrt();
    let f = |t: f64| -(depth(t)+(h-(y-t).powi(2)).max(0.).sqrt());
    const N: usize = 40;
    let scan: Vec<f64> = (0..=N).map(|i| y-w+2.*w*i as f64/N as f64).collect();
    let i = (0..=N).min_by(|&a,&b| f(scan[a]).total_cmp(&f(scan[b]))).unwrap();
    let (mut lo,mut hi) = (scan[i.saturating_sub(1)],scan[(i+1).min(N)]);
    let g = (5f64.sqrt()-1.)/2.;
    let (mut a,mut b) = (hi-g*(hi-lo),lo+g*(hi-lo));
    let (mut fa,mut fb) = (f(a),f(b));
    for _ in 0..80 {
        if fa < fb { hi = b; b = a; fb = fa; a = hi-g*(hi-lo); fa = f(a); }
        else { lo = a; a = b; fa = fb; b = lo+g*(hi-lo); fb = f(b); }
    }
    -f(0.5*(lo+hi)).min(f(scan[i]))
}

/// **What the round takes off over the lip's stretch and a ball's width each side** (`|y| < y`):
/// over each `(y, z)` the row from the balls' reach out to the wall, up to where they reach the
/// wall (bisected; the touch's height, `R`, off the stretch), after `z = s²`, where the round
/// leaves the floor with a square root; split where the stretch ends.
fn across_lip(y: f64) -> f64 {
    let rule = gauss_legendre(24);
    let row = |y: f64| -> f64 {
        let (mut lo,mut hi) = (0.,R);
        if reach(y,R) > 0. {
            for _ in 0..60 { let m = 0.5*(lo+hi); if reach(y,m) < 0. { lo = m } else { hi = m } }
        }
        composite(&rule,0.,hi.sqrt(),4,&|s: f64| -2.*s*reach(y,s*s).min(0.))
    };
    let ys = crossing();
    composite(&rule,-y,-ys,4,&row)+composite(&rule,-ys,ys,16,&row)+composite(&rule,ys,y,4,&row)
}

/// **The ball rolls on against the boss's lip**: where the wall below the boss is narrower than
/// its touch (`|y| < y*`) it touches the floor and the lip, its centre `R` from the circle; it
/// leaves the wall where its touch there reaches the lip, the two balls one there.  The piece cut
/// leaves the block valid, its spine is that closed form to 1e-7, its contact on the wall runs on
/// the touch's height or on the lip to 1e-7, and what it takes off is the rows under the balls'
/// envelope integrated (2.4410389253…) to 1e-8 of the block.
#[test]
fn a_ball_wider_than_the_wall_under_a_boss_rolls_on_against_its_lip() {
    let body = bossed();
    let tol = tolerance(body.size());
    let before = volume(&body);
    let round = roll(&body,[0.,HALF-1.,0.],R,tol).unwrap();
    assert!(!round.concave);
    let after = combined(&body,&round.piece,Op::Cut,0.).unwrap();
    after.check(10.*tol).unwrap();
    let ys = crossing();
    let [a,z] = round.spine.domain();
    for i in 0..=400 {
        let p = round.spine.point(a+(z-a)*i as f64/400.);
        let off = (p[0]-depth(p[1])).abs().max((p[2]-R).abs());
        assert!(off <= 1e-7,"the spine at y = {} stands {off:e} off the ball's centre",p[1]);
        if p[1].abs() < ys {
            assert!((off_lip(p)-R).abs() <= 1e-7,"the spine at y = {} is {} from the lip",p[1],off_lip(p));
        }
    }
    // the contact on the wall: at the touch's height, or on the lip
    let wall = round.contacts.iter().find(|c| { let [a,z] = c.domain(); c.point(0.5*(a+z))[0].abs() <= 1e-6 })
        .expect("a contact on the wall");
    let [a,z] = wall.domain();
    let mut on_lip = 0;
    for i in 0..=400 {
        let p = wall.point(a+(z-a)*i as f64/400.);
        let off = p[0].abs().max((p[2]-R).abs().min(off_lip(p)));
        assert!(off <= 1e-7,"the contact at y = {} stands {off:e} off the wall's touch and the lip",p[1]);
        if (p[2]-R).abs() > 1e-3 { on_lip += 1; }
    }
    assert!(on_lip > 40,"the contact runs along the lip at {on_lip} points of 401");
    let span = ys+R;
    let want = across_lip(span)+(1.-PI/4.)*R*R*2.*(HALF-span);
    let got = before-volume(&after);
    assert!((got-want).abs() <= 1e-8*body.size(),"the round takes off {got}, not {want} ({:e})",got-want);
}

/// **A run against a lip to a face that cuts it off** (#952): the block cut off by a plane under the
/// boss, square to the edge and leaning, at the lip's lowest point and past it, where the boss's own
/// cylinder faces out over the end. The round there is the whole block's, cut off by the plane.
#[test]
fn a_ball_rolls_against_a_lip_to_the_end_that_cuts_it_off() {
    let whole = bossed();
    let tol = tolerance(whole.size());
    let round = |b: &Brep,y: f64| {
        let p = roll(b,[0.,y,0.],R,tol).unwrap_or_else(|e| panic!("the edge at {y}: {e}"));
        combined(b,&p.piece,Op::Cut,0.).unwrap()
    };
    let done = round(&whole,HALF-1.);
    for (at,lean) in [(0.,0.),(0.5,0.),(1.2,0.),(0.5,0.4),(0.5,-0.4)] {
        let off = |b: &Brep| kept(b,[0.,at,0.],[lean,-1.,0.],0.).unwrap();
        let b = named(off(&whole));
        let rounded = round(&b,1.-HALF);
        rounded.check(10.*tol).unwrap_or_else(|e| panic!("cut off at {at}, leaning {lean}: {e}"));
        let (took,want) = (volume(&b)-volume(&rounded),volume(&b)-volume(&off(&done)));
        assert!((took-want).abs() < 1e-8*volume(&b),"cut off at {at}, leaning {lean}: {took} taken, {want} of the whole");
    }
}

/// **An edge's line past its end holds no ball in the middle of a run**: a floor round a wall's foot,
/// cut off with the wall's end at `y = 0` but for a leg whose sloping edge starts at the wall's far
/// corner there. That edge's line, run on past the corner, crosses the run between `y = 3` and
/// `y = 6`, and the ball touches nothing there: the round is the plain one, `(1 − π/4) R²` over the
/// wall's length (it lost a quarter of itself, in silence, and benchy's well's rim was refused).
#[test]
fn an_edge_run_on_past_its_end_holds_no_ball_in_mid_run() {
    const LENGTH: f64 = 9.;
    let floor = block([-6.,0.,-2.],[6.,12.,0.]).unwrap();
    let corners = [[1.,0.,-2.],[3.,-6.,-2.],[6.,-6.,-2.],[6.,0.,-2.]];
    let edges = (0..4).map(|i| ProfileEdge::Line {a:corners[i],b:corners[(i+1)%4]}).collect();
    let leg = prism(&Profile {origin:corners[0],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},0.,2.).unwrap();
    let wall = block([0.,0.,-1.],[1.,LENGTH,4.]).unwrap();
    let body = named(combined(&combined(&floor,&leg,Op::Union,0.).unwrap(),&wall,Op::Union,0.).unwrap());
    let round = roll(&body,[0.,4.,0.],R,tolerance(body.size())).unwrap();
    assert!(round.concave);
    let (got,want) = (volume(&round.piece),(1.-PI/4.)*R*R*LENGTH);
    assert!((got-want).abs() <= 1e-9*want,"the round holds {got}, not {want}");
}
