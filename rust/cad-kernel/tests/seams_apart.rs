//! **A round whose contact and crease cross different seams** (#948 item 4): a boss standing half
//! out of a housing's wall, beside its corner — the wall, the round of the corner's upright and each
//! one's round of the top rim, four faces meeting tangent at a point — its foot rounded. The crease
//! runs up the wall and over the wall's rim onto the top; the ball, standing off the boss, touches
//! the corner's round and its rim instead. What it adds is held to the sections square to the
//! ball's own spine, read from the two solids' distances in closed form.
use crate::common::rounds::{rolled_over,sub,unit};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{disc,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,V};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::f64::consts::{FRAC_PI_2,PI};

/// The housing: `±A` by `±B`, `H` tall, its uprights rounded to `R` and its top rim to `RIM`.
const A: f64 = 80.;
const B: f64 = 60.;
const H: f64 = 30.;
const R: f64 = 18.;
const RIM: f64 = 10.;
/// The boss's radius, its axis on the wall `y = B`, and its foot's ball.
const POST: f64 = 12.;
const BALL: f64 = 2.5;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

fn housing() -> Brep {
    let (z,x) = ([0.,0.,1.],[1.,0.,0.]);
    let at = |u: f64,v: f64| [u,v,0.];
    let arc = |c: V,from: f64| ProfileEdge::Arc {frame:Frame::new(c,z,x),r:R,span:Some([from,from+FRAC_PI_2])};
    let line = |p: V,q: V| ProfileEdge::Line {a:p,b:q};
    let plan = vec![
        line(at(-A+R,-B),at(A-R,-B)),arc(at(A-R,-B+R),-FRAC_PI_2),line(at(A,-B+R),at(A,B-R)),arc(at(A-R,B-R),0.),
        line(at(A-R,B),at(-A+R,B)),arc(at(-A+R,B-R),FRAC_PI_2),line(at(-A,B-R),at(-A,-B+R)),arc(at(-A+R,-B+R),PI)];
    let slab = named(prism(&Profile {names:vec![],origin:[0.;3],normal:z,loops:vec![plan]},0.,H).unwrap());
    let tol = tolerance(slab.size());
    let (cx,cy) = (A-R+R*0.5f64.sqrt(),B-R+R*0.5f64.sqrt());
    let mut rounded = slab.clone();
    for (x,y) in [(0.,B),(cx,cy),(A,0.),(cx,-cy),(0.,-B),(-cx,-cy),(-A,0.),(-cx,cy)] {
        let rim = roll(&slab,[x,y,H],RIM,tol).unwrap();
        rounded = named(combined(&rounded,&rim.piece,Op::Cut,0.).unwrap());
    }
    rounded
}

/// The point nearest `p` of what the housing stands `RIM` about: the plan drawn in by `RIM`, up to
/// `H − RIM`.
fn core(p: V) -> V {
    let (u,v) = ((p[0].abs()-(A-R)).max(0.),(p[1].abs()-(B-R)).max(0.));
    let k = if u.hypot(v) > R-RIM { (R-RIM)/u.hypot(v) } else { 1. };
    let on = |x: f64,flat: f64,over: f64| x.signum()*(x.abs().min(flat)+over*k);
    [on(p[0],A-R,u),on(p[1],B-R,v),p[2].min(H-RIM)]
}

/// How far `p` stands off the housing.
fn off(p: V) -> f64 { let d = sub(p,core(p)); (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt()-RIM }

/// What the ball round the boss at `x` leaves between it and the housing, up the wall, over the rims
/// and down: outside the housing (`out` 1), what the boss's foot adds; within it (−1), what the rim of
/// a notch the boss's shape takes off.
fn left(x: f64,out: f64) -> f64 {
    let round = |a: f64| [x+(POST+BALL)*a.cos(),B+(POST+BALL)*a.sin()];
    let level = |a: f64,z: f64| { let [u,v] = round(a); off([u,v,z])-out*BALL };
    let halve = |f: &dyn Fn(f64) -> f64,mut lo: f64,mut hi: f64| {
        for _ in 0..100 { let m = 0.5*(lo+hi); if f(m) < 0. { lo = m } else { hi = m } }
        0.5*(lo+hi)
    };
    // the angles round the boss the spine comes over the rim at, either side
    let ends = [-PI-1.,1.].map(|far| halve(&|a| level(a,H-RIM),-FRAC_PI_2,far));
    let post = |p: V| unit([x-p[0],B-p[1],0.]);
    let wall = |p: V| unit(sub(core(p),p)).map(|w| out*w);
    let to_post = |o: V,w: V| {
        let (u,v) = (o[0]-x,o[1]-B);
        let (a,h,c) = (w[0]*w[0]+w[1]*w[1],u*w[0]+v*w[1],u*u+v*v-POST*POST);
        if h >= 0. || h*h < a*c { f64::INFINITY } else { (-h-(h*h-a*c).sqrt())/a }
    };
    // (stepped on by the distance itself, which passes no point of the housing)
    let to_wall = |o: V,w: V| {
        let mut t = 0.;
        for _ in 0..200 {
            let d = out*off([0,1,2].map(|i| o[i]+t*w[i]));
            t += d;
            if d < 1e-13 || t > 4.*POST { break }
        }
        t
    };
    let ground = [([0.,0.,-1.],0.)];
    let along = |c: &dyn Fn(f64) -> V,span: [f64;2]| rolled_over(c,span,[&post,&wall],[&to_post,&to_wall],BALL,&ground,&[]);
    let upright = |a: f64| { let [u,v] = round(a); along(&|z| [u,v,z],[0.,H-RIM]) };
    let (mid,half) = (0.5*(ends[0]+ends[1]),0.5*(ends[1]-ends[0]));
    let over = |s: f64| {
        let a = mid-half*s.cos();
        let [u,v] = round(a);
        [u,v,halve(&|z| level(a,z),H-RIM,H+4.*BALL)]
    };
    upright(ends[0])+along(&over,[0.,PI])+upright(ends[1])
}

/// The housing with the boss at `x` joined to it, or cut from it (`op`), rounded where they meet: held
/// to the ball's sections.
fn rounded_at(body: &Brep,x: f64,op: Op) {
    let (out,shape) = match op { Op::Union => (1.,"foot"),_ => (-1.,"notch") };
    let post = prism(&disc([x,B,if out > 0. { 0. } else { -5. }],[0.,0.,1.],POST),0.,H+10.).unwrap();
    let whole = named(combined(body,&post,op,0.).unwrap());
    let piece = roll(&whole,[x,B-POST,H],BALL,tolerance(whole.size())).unwrap_or_else(|e| panic!("{shape} at {x}: {e}")).piece;
    let rounded = combined(&whole,&piece,op,0.).unwrap_or_else(|e| panic!("{shape} at {x}: {e}"));
    rounded.check(1e-6).unwrap();
    let (got,want) = (out*(volume(&rounded)-volume(&whole)),left(x,out));
    assert!((got-want).abs() < 1e-4*want,"{shape} at {x}: its round is {got}, the ball's sections {want}");
}

/// **The ball's contact rolls over the corner's faces while its crease runs over the wall's**: the
/// boss where the contact alone reaches just past the wall's edge (48.5), farther (49.5), and where
/// the crease ends on the corner's round as well (53), the two passing the point the four faces meet
/// at on either side of it. The last two were refused ("its contact crosses their seam in another
/// section than its edge does"); at 48.5 the ball was rolled on the wall's plane run on past its
/// edge, and added 0.94 of 115.69 too much.
#[test]
fn a_foot_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches() {
    let body = housing();
    for x in [48.5,49.5,53.] { rounded_at(&body,x,Op::Union); }
}

/// The same with the ball inside the material: the rim of a notch of the boss's shape.
#[test]
fn a_notch_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches() {
    let body = housing();
    for x in [49.5,53.] { rounded_at(&body,x,Op::Cut); }
}

/// **The crease runs up the seam itself**: the boss's side in line with the wall's edge (50), so its
/// crease runs up between the boss and the corner's round to the point the four faces meet at, and
/// on over the wall's rim, which the corner's round meets at that point alone. It was refused, as
/// the two share no seam there. The foot, and a notch's rim.
#[test]
fn a_foot_whose_crease_runs_up_a_housings_seam_is_rounded() {
    let body = housing();
    rounded_at(&body,50.,Op::Union);
    rounded_at(&body,50.,Op::Cut);
}
