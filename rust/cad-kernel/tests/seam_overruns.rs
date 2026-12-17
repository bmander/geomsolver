//! **A ball whose contact runs off its face across a tangent seam** (#1161 item 1, brep-bench's
//! benchy, its gunwale's outer rim under the band): a step's inside edge, its ledge narrowing
//! where a hole's rim rounded into it comes near, is rounded by a ball wider than the ledge there.
//! Over that stretch the ball touches the hole's rounded rim, not the ledge: the round is the
//! envelope of balls touching the wall and the rim's torus, each in its closed form.
use crate::common::rounds::{composite,gauss_legendre};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,Rigid,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::PI;

/// The ball rounding the step's inside edge, and the hole's rim's.
const R: f64 = 1.;
const RIM: f64 = 1.;
/// The hole: its axis's `x` (on `y = 0`, upright) and radius; the circle the rim's torus is
/// about, `RIM` under the ledge, is `HOLE + RIM` round.
const AXIS: f64 = 6.6;
const HOLE: f64 = 5.;
const CORE: f64 = HOLE+RIM;
/// How far along `y` the step runs each way.
const HALF: f64 = 6.;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The step: a ledge `z ≤ 0` out to `x = 9`, a wall `x ≤ 0` up to `z = 4`, a hole through the
/// ledge whose rim is rounded to `RIM`, its torus coming within `AXIS − CORE` of the wall, less
/// than the ball's touch `R` off it.
fn step() -> Brep {
    let ledge = block([-3.,-HALF,-3.],[9.,HALF,0.]).unwrap();
    let wall = block([-3.,-HALF,0.],[0.,HALF,4.]).unwrap();
    holed(combined(&ledge,&wall,Op::Union,0.).unwrap())
}

/// `body` with the hole through its ledge, the hole's rim rounded to `RIM`.
fn holed(body: Brep) -> Brep {
    let body = named(body);
    let hole = prism(&disc([AXIS,0.,-5.],[0.,0.,1.],HOLE),0.,10.).unwrap();
    let body = named(combined(&body,&hole,Op::Cut,0.).unwrap());
    let tol = tolerance(body.size());
    let rim = roll(&body,[AXIS-HOLE,0.,0.],RIM,tol).unwrap();
    named(combined(&body,&rim.piece,if rim.concave { Op::Union } else { Op::Cut },0.).unwrap())
}

/// Where the ball's touch on the ledge, `R` off the wall, reaches the rim's seam: `±y*`.
fn crossing() -> f64 { (CORE*CORE-(AXIS-R).powi(2)).sqrt() }

/// The ball's centre's height over `y`: on the ledge `R`; past the seam, `R + RIM` from the
/// torus's core circle with its centre `R` off the wall.
fn height(y: f64) -> f64 {
    let out = (AXIS-R).hypot(y)-CORE;
    if out >= 0. { R } else { -RIM+((R+RIM).powi(2)-out*out).sqrt() }
}

/// Where the ball over `y` touches the ledge, or past the seam the torus: toward the core circle's
/// point nearest its centre.
fn touch(y: f64) -> V {
    if y.abs() >= crossing() { return [R,y,0.] }
    let c = [R,y,height(y)];
    let d = (R-AXIS).hypot(y);
    let core = [AXIS+CORE*(R-AXIS)/d,CORE*y/d,-RIM];
    let w = [core[0]-c[0],core[1]-c[1],core[2]-c[2]];
    let l = (w[0]*w[0]+w[1]*w[1]+w[2]*w[2]).sqrt();
    [c[0]+R*w[0]/l,c[1]+R*w[1]/l,c[2]+R*w[2]/l]
}

/// The step's top at `(x, y)`: the ledge, or the rim's torus inside its seam.
fn floor(x: f64,y: f64) -> f64 {
    let d = (x-AXIS).hypot(y);
    if d >= CORE { 0. } else { -RIM+(RIM*RIM-(CORE-d).powi(2)).max(0.).sqrt() }
}

/// The round's underside at `(x, y)`: the lowest of the balls over it, each over its own `y'` — a
/// scan for the least, then golden sections about it.
fn envelope(x: f64,y: f64) -> f64 {
    let h = R*R-(x-R).powi(2);
    let w = h.max(0.).sqrt();
    let f = |t: f64| height(t)-(h-(y-t).powi(2)).max(0.).sqrt();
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
    f(0.5*(lo+hi)).min(f(scan[i]))
}

/// **What the round adds over the seam's stretch** (`|y| < y*`): over each `y` the column from the
/// step's top up to the round's underside, from the wall out to the touch — the ledge's past the
/// seam where the ball rolls on the torus, its `y'` found by bisection — after `x = s²`, where the
/// round leaves the wall with a square root; split where the seam crosses the column.
fn across_seam() -> f64 {
    let rule = gauss_legendre(24);
    let ys = crossing();
    let reach = |y: f64| -> f64 {
        if y.abs() >= ys { return R }
        let (mut lo,mut hi) = (-ys,ys);
        for _ in 0..100 { let m = 0.5*(lo+hi); if touch(m)[1] < y { lo = m } else { hi = m } }
        touch(0.5*(lo+hi))[0]
    };
    let column = |y: f64| -> f64 {
        let f = |x: f64| envelope(x,y)-floor(x,y);
        let g = |s: f64| 2.*s*f(s*s);
        let (out,seam) = (reach(y),AXIS-(CORE*CORE-y*y).sqrt());
        if seam < out { composite(&rule,0.,seam.sqrt(),2,&g)+composite(&rule,seam,out,2,&f) }
        else { composite(&rule,0.,out.sqrt(),2,&g) }
    };
    composite(&rule,-ys,ys,8,&column)
}

/// The corner's section a ball of `R` rounds off where it touches a plane wall and a plane floor
/// square to it: `(1 − π/4) R²`.
fn section() -> f64 { (1.-PI/4.)*R*R }

/// **The ball rolls on across the seam onto the rim**: where the ledge is narrower than its touch
/// (`|y| < y*`) it touches the wall and the torus, its centre `R + RIM` from the core circle; it
/// changes face where its touch on the ledge reaches the seam, the two balls one there. Its spine
/// is that closed form to 1e-7, its face on the rim spans the seam's stretch `±y*` to 1e-8 (the
/// rim's round is itself a fitted canal, its seam within its fit of the circle), and what it adds
/// is the columns under the balls' envelope integrated (2.4987029…) to 1e-8 of the step.
#[test]
fn a_ball_wider_than_its_ledge_rolls_on_across_the_seam_onto_the_rim() {
    let body = step();
    let tol = tolerance(body.size());
    let before = volume(&body);
    let round = roll(&body,[0.,0.,0.],R,tol).unwrap();
    assert!(round.concave);
    let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    // the spine: each point of it the ball's centre over its own `y`
    let [a,z] = round.spine.domain();
    for i in 0..=200 {
        let p = round.spine.point(a+(z-a)*i as f64/200.);
        let off = ((p[0]-R).powi(2)+(p[2]-height(p[1])).powi(2)).sqrt();
        assert!(off <= 1e-7,"the spine at y = {} stands {off:e} off the ball's centre",p[1]);
    }
    // the piece's face on the rim's round, between the seam and the touch: from `−y*` to `y*`
    let ys = crossing();
    let rim = round.piece.faces().iter().find(|f| !matches!(f.surface,cad_kernel::geom::Surface::Plane(_))
        && f.name.joined() != "round").expect("a face on the rim's round");
    let ys_of = rim.loops.iter().flatten().map(|c| round.piece.vertices()[round.piece.edges()[c.edge.index()].v[0].index()].p[1]);
    let span = ys_of.fold([f64::INFINITY,f64::NEG_INFINITY],|s,y| [s[0].min(y),s[1].max(y)]);
    assert!((span[0]+ys).abs() <= 1e-8 && (span[1]-ys).abs() <= 1e-8,"the face on the rim spans {span:?}, not ±{ys}");
    // (on the ledge beyond the seam's stretch, the corner's section swept)
    let want = across_seam()+2.*section()*(HALF-crossing());
    let got = volume(&after)-before;
    assert!((got-want).abs() <= 1e-8*body.size(),"the round adds {got}, not {want} ({:e})",got-want);
}

/// A boss whose plan is a rectangle `[−6, 0] × [−8, 8]`, its corners rounded to `ROUND`, leaning
/// `LEAN` about the `x` axis — its walls `x = 0` and `x = −6` still square to the plate, the rest
/// leaning — standing on a plate `−4 ≤ z ≤ 0`, holed beside its wall `x = 0` as the step is, or not.
const ROUND: f64 = 2.;
const LEAN: f64 = 10.*PI/180.;

fn boss(hole: bool) -> Brep {
    let plate = block([-10.,-12.,-4.],[9.,12.,0.]).unwrap();
    let (x0,x1,y0,y1) = (-6.,0.,-8.,8.);
    let c = ROUND;
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]};
    let arc = |o: [f64;2],from: f64| ProfileEdge::Arc {frame:Frame::new([o[0],o[1],0.],[0.,0.,1.],[from.cos(),from.sin(),0.]),r:c,
        span:Some([0.,PI/2.])};
    let edges = vec![line([x0+c,y0],[x1-c,y0]),arc([x1-c,y0+c],-PI/2.),line([x1,y0+c],[x1,y1-c]),arc([x1-c,y1-c],0.),
        line([x1-c,y1],[x0+c,y1]),arc([x0+c,y1-c],PI/2.),line([x0,y1-c],[x0,y0+c]),arc([x0+c,y0+c],PI)];
    let boss = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},-2.,6.).unwrap()
        .moved(&Rigid::turn([0.;3],[1.,0.,0.],LEAN));
    let body = combined(&plate,&boss,Op::Union,0.).unwrap();
    if hole { holed(body) } else { named(body) }
}

/// What the ball rolled round the boss's foot from `(0, 0, 0)` adds to `body`, and its spine.
fn rounded(body: &Brep) -> (f64,cad_kernel::nurbs::BSpline) {
    let tol = tolerance(body.size());
    let round = roll(body,[0.,0.,0.],R,tol).unwrap();
    assert!(round.concave);
    let after = combined(body,&round.piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    (volume(&after)-volume(body),round.spine)
}

/// **The ball rolled round a leaning boss's foot runs across the seam beside its wall**: the crease
/// round the foot closes on itself, smooth across each corner, the contact on each wall crossing
/// its seam with the corner's leaning cylinder in another section than the crease's vertex — the
/// smooth crease's one canal (`smooth::roll_on`) — and the plate one face round it, a ring between
/// the crease and the contact. Beside the wall `x = 0`, square to the plate, the ball rolls onto
/// the hole's rim as the step's does, its spine the step's closed form to 1e-7; and what it adds
/// beyond what it adds round the same boss on a plate with no hole is the step's columns over the
/// seam's stretch less the corner's section swept there, to 1e-8 of the plate.
#[test]
fn a_ball_round_a_leaning_boss_rolls_on_across_the_seam_beside_its_wall() {
    let (holed,spine) = rounded(&boss(true));
    let (whole,_) = rounded(&boss(false));
    let [a,z] = spine.domain();
    for i in 0..=400 {
        let p = spine.point(a+(z-a)*i as f64/400.);
        if p[0] < 0.5 || p[1].abs() > 5. { continue }
        let off = ((p[0]-R).powi(2)+(p[2]-height(p[1])).powi(2)).sqrt();
        assert!(off <= 1e-7,"the spine at y = {} stands {off:e} off the ball's centre",p[1]);
    }
    let want = across_seam()-2.*section()*crossing();
    assert!((holed-whole-want).abs() <= 1e-8*24.,"the seam's stretch adds {}, not {want} ({:e})",holed-whole,holed-whole-want);
}
