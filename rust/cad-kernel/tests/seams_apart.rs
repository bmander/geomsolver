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

/// A boss of radius `PIN` standing square out of the wall `y = B` below its corner, its crease a
/// loop up the wall and over the wall's rim, and its foot's contact a loop past the corner: the
/// wall, the upright's round, that round's rim and the wall's rim.
const PIN: f64 = 10.;
const PIN_AT: [f64;2] = [51.5,14.];

/// What the ball rolled round a pin of `pin` at `at` leaves between it and the housing (`out` as in `left`).
fn left_round(at: [f64;2],pin: f64,out: f64) -> f64 {
    let c = |a: f64| {
        let (x,z) = (at[0]+(pin+BALL)*a.cos(),at[1]+(pin+BALL)*a.sin());
        let (mut lo,mut hi) = (B-RIM+1.,B+4.*BALL);
        for _ in 0..100 { let m = 0.5*(lo+hi); if off([x,m,z])-out*BALL < 0. { lo = m } else { hi = m } }
        [x,0.5*(lo+hi),z]
    };
    let side = |p: V| unit([at[0]-p[0],0.,at[1]-p[2]]);
    let wall = |p: V| unit(sub(core(p),p)).map(|w| out*w);
    let to_pin = |o: V,w: V| {
        let (u,v) = (o[0]-at[0],o[2]-at[1]);
        let (a,h,c) = (w[0]*w[0]+w[2]*w[2],u*w[0]+v*w[2],u*u+v*v-pin*pin);
        if h >= 0. || h*h < a*c { f64::INFINITY } else { (-h-(h*h-a*c).sqrt())/a }
    };
    let to_wall = |o: V,w: V| {
        let mut t = 0.;
        for _ in 0..200 {
            let d = out*off([0,1,2].map(|i| o[i]+t*w[i]));
            t += d;
            if d < 1e-13 || t > 4.*pin { break }
        }
        t
    };
    // (the spine's curvature jumps where it passes from over one face to over the next, at the wall's
    // two seams' lines: summed between them)
    let (rim,upright) = (((H-RIM-at[1])/(pin+BALL)).asin(),((A-R-at[0])/(pin+BALL)).acos());
    let turns = [-upright,rim,upright,PI-rim,2.*PI-upright];
    turns.windows(2).map(|s| rolled_over(&c,[s[0],s[1]],[&side,&wall],[&to_pin,&to_wall],BALL,&[],&[])).sum()
}

/// **A crease that closes on itself, its ball's contact over other faces than its own**: the pin's
/// foot, and the rim of a hole of its shape, held to the ball's sections. The ball was rolled on the
/// crease's own faces run on past their edges, and the foot 1.7% too much, with nothing said.
#[test]
fn a_closed_foot_beside_a_housings_corner_is_rounded_on_the_faces_its_ball_touches() {
    let body = housing();
    for (op,out,shape) in [(Op::Union,1.,"foot"),(Op::Cut,-1.,"hole")] {
        let pin = prism(&disc([PIN_AT[0],40.,PIN_AT[1]],[0.,1.,0.],PIN),0.,40.).unwrap();
        let whole = named(combined(&body,&pin,op,0.).unwrap());
        let piece = roll(&whole,[PIN_AT[0],B,PIN_AT[1]-PIN],BALL,tolerance(whole.size())).unwrap_or_else(|e| panic!("{shape}: {e}")).piece;
        let rounded = combined(&whole,&piece,op,0.).unwrap_or_else(|e| panic!("{shape}: {e}"));
        rounded.check(1e-6).unwrap();
        let (got,want) = (out*(volume(&rounded)-volume(&whole)),left_round(PIN_AT,PIN,out));
        assert!((got-want).abs() < 1e-4*want,"{shape}: its round is {got}, the ball's sections {want}");
    }
}

/// **A closed crease whose ball leaves the body is refused**, not rolled on a face's surface run on
/// past its edge: a pin whose foot's ball would touch the wall below the housing's own foot, built
/// on the wall run on down. The foot, and a hole of the pin's shape.
#[test]
fn a_closed_foot_whose_ball_runs_off_the_body_is_refused() {
    let body = housing();
    for op in [Op::Union,Op::Cut] {
        let round = |x: f64,z: f64,pin: f64,ball: f64| {
            let pin_at = prism(&disc([x,40.,z],[0.,1.,0.],pin),0.,40.).unwrap();
            let whole = named(combined(&body,&pin_at,op,0.).unwrap());
            roll(&whole,[x,B,z-pin],ball,tolerance(whole.size()))
        };
        assert!(round(52.,12.,10.,3.).is_err());
    }
}

/// **A closed crease that touches one seam and crosses another** (#948): a pin of 9 whose side
/// touches the wall's seam with the upright's round and whose top crosses the wall's rim, at the touch
/// and a tenth and a hair to either side. At the touch it was refused, "larger than the faces round it
/// can hold", and before that its hole's rim came out 3% too small.
#[test]
fn a_closed_crease_touching_one_seam_and_crossing_another_is_rounded() {
    let body = housing();
    for (op,out) in [(Op::Union,1.),(Op::Cut,-1.)] {
        for d in [-0.1,-1e-6,0.,1e-6,0.1] {
            let (x,said) = (A-R-9.+d,format!("{op:?}, {d} past the touch"));
            let pin = prism(&disc([x,40.,13.],[0.,1.,0.],9.),0.,40.).unwrap();
            let whole = named(combined(&body,&pin,op,0.).unwrap());
            let piece = roll(&whole,[x,B,4.],BALL,tolerance(whole.size())).unwrap_or_else(|e| panic!("{said}: {e}")).piece;
            let rounded = combined(&whole,&piece,op,0.).unwrap_or_else(|e| panic!("{said}: {e}"));
            rounded.check(1e-6).unwrap();
            let (got,want) = (out*(volume(&rounded)-volume(&whole)),left_round([x,13.],9.,out));
            assert!((got-want).abs() < 1e-5*want,"{said}: its round is {got}, the ball's sections {want}");
        }
    }
}

/// A slab `±30` square and 20 tall, the edge of its top along `x = 30` rounded to 5, or (`wall`) a wall
/// standing on it from `x = 20` whose foot is rounded to 5: the top goes on tangent into that round at
/// `x = 25`, down from it, or at 15, up.
fn beside_a_round(wall: bool) -> Brep {
    let block = |x0: f64,h: f64| cad_kernel::build::block([x0,-30.,0.],[30.,30.,h]).unwrap();
    let (slab,at,op) = if wall { (combined(&block(-30.,20.),&block(20.,50.),Op::Union,0.).unwrap(),20.,Op::Union) } else { (block(-30.,20.),30.,Op::Cut) };
    let slab = named(slab);
    let round = roll(&slab,[at,0.,20.],5.,tolerance(slab.size())).unwrap();
    named(combined(&slab,&round.piece,op,0.).unwrap())
}

/// What a ball of 2 rolled round a post of 8 at `x` leaves between it and `beside_a_round`'s top and
/// round: outside the material (`out` 1), a foot, or within it (−1), a mouth.
fn left_beside(x: f64,wall: bool,out: f64) -> f64 {
    let (post,ball,seam) = (8.,2.,if wall { 15. } else { 25. });
    // the way out of the material at the point of its surface nearest `p`, and how far `p` stands off it
    let off = |p: V| -> (V,f64) {
        let w = [p[0]-seam,0.,p[2]-if wall { 25. } else { 15. }];
        let far = w[0].hypot(w[2]);
        if w[0] <= 0. { ([0.,0.,1.],p[2]-20.) } else if wall { (w.map(|w| -w/far),5.-far) } else { (w.map(|w| w/far),far-5.) }
    };
    let c = |a: f64| {
        let (u,v) = (x+(post+ball)*a.cos(),(post+ball)*a.sin());
        let (mut lo,mut hi) = if wall { (16.,24.9) } else { (15.1,24.) };
        for _ in 0..100 { let m = 0.5*(lo+hi); if off([u,v,m]).1 < out*ball { lo = m } else { hi = m } }
        [u,v,0.5*(lo+hi)]
    };
    let to_axis = |p: V| unit([x-p[0],-p[1],0.]);
    let ground = |p: V| off(p).0.map(|n| -out*n);
    let to_post = |o: V,w: V| {
        let (u,v) = (o[0]-x,o[1]);
        let (a,h,c) = (w[0]*w[0]+w[1]*w[1],u*w[0]+v*w[1],u*u+v*v-post*post);
        if h >= 0. || h*h < a*c { f64::INFINITY } else { (-h-(h*h-a*c).sqrt())/a }
    };
    let to_ground = |o: V,w: V| {
        let mut t = 0.;
        for _ in 0..400 { let d = out*off([0,1,2].map(|i| o[i]+t*w[i])).1; t += d; if d < 1e-13 || t > 4.*post { break } }
        t
    };
    // (summed between where the ball passes over the seam)
    let s = ((seam-x)/(post+ball)).acos();
    [[-s,s],[s,2.*PI-s]].iter().map(|&w| rolled_over(&c,w,[&to_axis,&ground],[&to_post,&to_ground],ball,&[],&[])).sum()
}

/// **A closed crease whose ball reaches across a seam the crease comes near and does not cross, or
/// touches** (#948): a post's foot and its hole's mouth on a top that goes on into a round, its side
/// 1 short of their seam, 0.1, on it, a hair past it and 0.5 past. Short of the seam and on it, all were
/// refused, the top "larger than it can hold". Held to the ball's sections, which run on through the
/// touch. The post's circle starts at the seam, and a turn from it, its crease then in two edges there.
#[test]
fn a_closed_crease_beside_a_seam_it_does_not_cross_is_rounded_on_the_faces_its_ball_touches() {
    for wall in [false,true] {
        let body = beside_a_round(wall);
        let touch = if wall { 7. } else { 17. };
        for (op,out) in [(Op::Union,1.),(Op::Cut,-1.)] {
            for (d,turn) in [(-1.,0.),(-0.1,0.),(-1e-6,0.),(0.,0.),(0.,0.7),(1e-6,0.),(0.5,0.)] {
                let x: f64 = touch+d;
                let said = format!("{op:?} at {x}, turned {turn}, a wall {wall}");
                let (sin,cos) = f64::sin_cos(turn);
                let foot = if out > 0. { 10. } else { 5. };
                let mut plan = disc([x,0.,foot],[0.,0.,1.],8.);
                plan.loops = vec![vec![ProfileEdge::Arc {frame:Frame {o:[x,0.,foot],x:[cos,sin,0.],y:[-sin,cos,0.],z:[0.,0.,1.]},r:8.,span:None}]];
                let post = prism(&plan,0.,35.).unwrap();
                let whole = named(combined(&body,&post,op,0.).unwrap());
                let piece = roll(&whole,[x-8.,0.,20.],2.,tolerance(whole.size())).unwrap_or_else(|e| panic!("{said}: {e}")).piece;
                let rounded = combined(&whole,&piece,op,0.).unwrap_or_else(|e| panic!("{said}: {e}"));
                rounded.check(1e-6).unwrap();
                let (got,want) = (out*(volume(&rounded)-volume(&whole)),left_beside(x,wall,out));
                assert!((got-want).abs() < 1e-5*want,"{said}: its round is {got}, the ball's sections {want}");
            }
        }
    }
}

/// **A crease on a side in pieces of one surface is rolled as on the side whole** (#948): the slab
/// parted across `x` in two at `y = part`, each half's top and round its own faces, a post's foot and
/// its hole's mouth on both. A line drawn over the top through the post parts its crease in two runs,
/// and past the seam the ball touches the other half's round where its crease does not reach it (the
/// post at 17.1, parted at 3): that round was read as coming back over the line it was entered by,
/// 1.3 off it. Each is the one ball rolled round, asked of the recipe as a run of a whole crease.
#[test]
fn a_crease_on_a_side_in_pieces_of_one_surface_is_rolled_as_on_the_side_whole() {
    use cad_kernel::recipe::plan::{Mode,Plan};
    use cad_kernel::recipe::{Body,Given,Lowered,Named,Node,Recipe,Rolled,Whole};
    for wall in [false,true] {
        let body = beside_a_round(wall);
        let touch = if wall { 7. } else { 17. };
        for part in [0.,3.] {
            let half = |y0: f64,y1: f64| combined(&body,&cad_kernel::build::block([-40.,y0,-10.],[40.,y1,60.]).unwrap(),Op::Common,0.).unwrap();
            let parted = named(combined(&named(half(-40.,part)),&named(half(part,40.)),Op::Union,0.).unwrap());
            assert!((volume(&parted)-volume(&body)).abs() < 1e-9*volume(&body));
            // apart from the kernel: the top is two faces of its plane
            let tops = parted.faces().iter().filter(|f| matches!(f.surface,cad_kernel::geom::Surface::Plane(fr)
                if (fr.o[2]-20.).abs() < 1e-9 && fr.z[2].abs() > 1.-1e-12)).count();
            assert_eq!(tops,2);
            for (op,out) in [(Op::Union,1.),(Op::Cut,-1.)] {
                for d in [-1.,0.,0.1,0.5] {
                    let x: f64 = touch+d;
                    let said = format!("{op:?} at {x}, parted at {part}, a wall {wall}");
                    let foot = if out > 0. { 10. } else { 5. };
                    let post = prism(&disc([x,0.,foot],[0.,0.,1.],8.),0.,35.).unwrap();
                    let whole = named(combined(&parted,&post,op,0.).unwrap());
                    let run = Rolled {at:[x-8.,0.,20.],radius:2.,flat:None,cuts:Vec::new(),kept:Vec::new(),wedge:Vec::new(),beside:false,
                        whole:Some(Whole {within:[[-100.;3],[100.;3]],cuts:Vec::new()})};
                    let lowered = Lowered {pieces:Vec::new(),corners:Vec::new(),rolled:vec![run],joins:Vec::new(),gaps:Vec::new(),
                        stratum:Some(Body {stock:0,..Body::default()}),beyond:Vec::new()};
                    let recipe = Recipe {root:1,nodes:vec![
                        Named {id:0,name:"body".into(),said:None,node:Node::Given(Given::of(std::sync::Arc::new(whole.clone())))},
                        Named {id:1,name:"round".into(),said:None,node:Node::Lowered(lowered)}]};
                    let piece = Plan::new(&recipe,Mode::Plain).unnamed().built().unwrap_or_else(|e| panic!("{said}: {e}"));
                    let rounded = combined(&whole,&piece,op,0.).unwrap_or_else(|e| panic!("{said}: {e}"));
                    rounded.check(1e-6).unwrap();
                    let (got,want) = (out*(volume(&rounded)-volume(&whole)),left_beside(x,wall,out));
                    assert!((got-want).abs() < 1e-5*want,"{said}: its round is {got}, the ball's sections {want}");
                }
            }
        }
    }
}

/// The area the ball leaves between the boss and what it rests on, `q` (off the boss's axis, along
/// the wall), its centre at `c`: about the centre, from the crease round to `q`.
fn section(c: [f64;2],q: f64) -> f64 {
    let n = 20_000;
    let (from,to) = ((-c[1]).atan2(-c[0]),(-c[1]).atan2(q-c[0]));
    let span = (to-from).rem_euclid(2.*PI);
    (0..n).map(|i| {
        let a = from+span*(i as f64+0.5)/n as f64;
        let (x,y) = (a.cos(),a.sin());
        let (b,over) = (c[0]*x+c[1]*y,c[0]*c[0]+c[1]*c[1]-POST*POST);
        let post = if b < 0. && b*b > over { -b-(b*b-over).sqrt() } else { f64::INFINITY };
        let wall = if y < 0. { -c[1]/y } else { f64::INFINITY };
        0.5*(post.min(wall).powi(2)-BALL*BALL)*span/n as f64
    }).sum()
}

/// **A face that ends under the ball between a crease's two ends** is refused, not rolled over: a
/// pocket in the wall beside the boss's foot, its near edge short of where the ball would touch the
/// wall (14.28 off the boss's axis). The ball rests on that edge there, its section of area 0.696
/// beside a pocket from 13.3, and the wall run on over the pocket gave 1.010: the foot came out as
/// if the wall were whole. Over the wall and its rim alone (0), and with the contact round the
/// corner (49.5). A pocket the ball stands clear of leaves the round what it was. Were one built, it
/// would be less than the whole wall's by those sections' difference along the pocket, but for the
/// millimetre and a half at each end in which the ball comes down off the pocket's ends.
#[test]
fn a_pocket_under_the_ball_between_its_creases_ends_is_refused() {
    let body = housing();
    let pocket = |near: f64,far: f64| {
        let (a,z) = (near.min(far),near.max(far));
        let c = [[a,B-3.],[z,B-3.],[z,B+5.],[a,B+5.]];
        let line = |i: usize| ProfileEdge::Line {a:[c[i][0],c[i][1],6.],b:[c[(i+1)%4][0],c[(i+1)%4][1],6.]};
        let plan = Profile {names:vec![],origin:[0.,0.,6.],normal:[0.,0.,1.],loops:vec![(0..4).map(line).collect()]};
        combined(&body,&prism(&plan,0.,8.).unwrap(),Op::Cut,0.).unwrap()
    };
    let (edge,far) = (13.3,POST+BALL);
    let on_wall = (far*far-BALL*BALL).sqrt();
    let off = (far*far-BALL*BALL+edge*edge)/(2.*edge);
    let areas = [section([on_wall,BALL],on_wall),section([off,(far*far-off*off).sqrt()],edge)];
    assert!((areas[0]-1.0102).abs() < 1e-4 && (areas[1]-0.6955).abs() < 1e-4,"{areas:?}");
    let most = left(0.,1.)-5.*(areas[0]-areas[1]);
    for (x,side) in [(0.,1.),(49.5,-1.)] {
        rounded_at(&pocket(x+side*14.4,x+side*21.),x,Op::Union);
        let cut = pocket(x+side*edge,x+side*21.);
        let post = prism(&disc([x,B,0.],[0.,0.,1.],POST),0.,H+10.).unwrap();
        let whole = named(combined(&cut,&post,Op::Union,0.).unwrap());
        match roll(&whole,[x,B-POST,H],BALL,tolerance(whole.size())) {
            Err(e) => assert!(e.to_string().contains("can hold: `face"),"at {x}: {e}"),
            Ok(rolled) => {
                let got = volume(&combined(&whole,&rolled.piece,Op::Union,0.).unwrap())-volume(&whole);
                panic!("at {x}: its round is {got}; at 0 the foot is {most} at most")
            }
        }
    }
}

/// **A round no ball stands in is refused as that** (#948): a hole's mouth 3 from the slab's side, and
/// 2, the edge between rounded, asked for a ball 4 across. Said as "rolls off its offsets' meeting", it
/// read as a round the kernel had yet to build. Told of the wall, where it is thinnest and how thick.
#[test]
fn a_mouth_whose_wall_is_thinner_than_the_ball_is_refused_by_the_wall() {
    for (x,thick) in [(19.,3.),(20.,2.)] {
        // (the hole's circle started by the wall, and away from it, where the ball stands at first)
        for turn in [0.,1.,PI] {
            let (sin,cos) = f64::sin_cos(turn);
            let mut plan = disc([x,0.,5.],[0.,0.,1.],8.);
            plan.loops = vec![vec![ProfileEdge::Arc {frame:Frame {o:[x,0.,5.],x:[cos,sin,0.],y:[-sin,cos,0.],z:[0.,0.,1.]},r:8.,span:None}]];
            let whole = named(combined(&beside_a_round(false),&prism(&plan,0.,35.).unwrap(),Op::Cut,0.).unwrap());
            let e = roll(&whole,[x-8.,0.,20.],2.,tolerance(whole.size())).err().unwrap_or_else(|| panic!("at {x}: built"));
            assert!(e.msg.contains(&format!("it is {thick} thick at the most, and the ball is 4 across")),"at {x}, turned {turn}: {e}");
            // (shown to be no shape at all, not one left unfinished)
            assert_eq!(e.kind,cad_kernel::Kind::Impossible,"at {x}, turned {turn}");
            let Some(cad_kernel::error::Witness::Point(p)) = e.witness else { panic!("at {x}: no place: {e}") };
            assert!((p[0]-x-8.).abs() < 1e-3 && p[1].abs() < 0.1,"at {x}, turned {turn}: {p:?}");
        }
    }
}

/// A plinth `±20` square, its uprights rounded to 4, its top rising by `SLOPE` along `x` through the
/// origin; the post of 17 standing on it, the post's foot, and the ball rolled round the top's rim.
const PLINTH: f64 = 20.;
const UPRIGHT: f64 = 4.;
const POLE: f64 = 17.;
const SLOPE: f64 = 0.1;
const FOOT: f64 = 2.;
const OVER: f64 = 1.5;

/// What the ball `OVER` rolled round the rim of the plinth's top takes, the post standing `square` to
/// the top or upright: its centre `OVER` within the plinth's sides and as far below its top and the post's foot. Above the two
/// stands every point nearer than `FOOT` to a centre the foot's ball has room at: `FOOT` over the top
/// or higher, and `FOOT` off the post or farther.
fn taken_round_the_plinth(square: bool) -> f64 {
    let up = unit([-SLOPE,0.,1.]);
    let of = |u: V,v: V| u[0]*v[0]+u[1]*v[1]+u[2]*v[2];
    // the foot's centres, round an ellipse or a circle: its middle and its two half axes
    let far = POLE+FOOT;
    let (o,u,v) = (if square { up.map(|x| FOOT*x) } else { [0.,0.,FOOT/up[2]] },
        if square { unit([1.,0.,SLOPE]).map(|x| far*x) } else { [far,0.,far*SLOPE] },[0.,far,0.]);
    // the way from `p` to the nearest such centre, and how far below the surface `p` stands
    let above = |p: V| -> (V,f64) {
        let d = FOOT-of(p,up);
        let q = sub([0,1,2].map(|i| p[i]+d*up[i]),o);
        let (x,y) = (of(q,u)/of(u,u),of(q,v)/of(v,v));
        if x.hypot(y) >= 1. { return (up,d-FOOT) }
        let mut a = y.atan2(x);
        let ring = |a: f64| { let (sin,cos) = f64::sin_cos(a); [0,1,2].map(|i| o[i]+cos*u[i]+sin*v[i]) };
        for _ in 0..30 {
            let (c,(sin,cos)) = (sub(ring(a),p),a.sin_cos());
            let (t,k) = ([0,1,2].map(|i| cos*v[i]-sin*u[i]),[0,1,2].map(|i| -cos*u[i]-sin*v[i]));
            let by = of(c,t)/(of(t,t)+of(c,k));
            a -= by;
            if by.abs() < 1e-14 { break }
        }
        let c = sub(ring(a),p);
        (unit(c),of(c,c).sqrt()-FOOT)
    };
    // how far within the plinth's sides `p` stands, and the way out
    let within = |p: V| -> (V,f64) {
        let q = [0,1].map(|i| p[i].abs()-(PLINTH-UPRIGHT));
        let far = q[0].max(0.).hypot(q[1].max(0.));
        if far > 0. { ([p[0].signum()*q[0].max(0.)/far,p[1].signum()*q[1].max(0.)/far,0.],UPRIGHT-far) }
        else if q[0] > q[1] { ([p[0].signum(),0.,0.],UPRIGHT-q[0]) } else { ([0.,p[1].signum(),0.],UPRIGHT-q[1]) }
    };
    // half the way round, by its length: from (18.5, 0) over y > 0 to (−18.5, 0)
    let (r,flat) = (UPRIGHT-OVER,PLINTH-UPRIGHT);
    let turn = r*FRAC_PI_2;
    let on = |s: f64| {
        let corner = |x: f64,a: f64| [x+r*a.cos(),flat+r*a.sin()];
        let [x,y] = if s < flat { [flat+r,s] }
            else if s < flat+turn { corner(flat,(s-flat)/r) }
            else if s < 3.*flat+turn { [2.*flat+turn-s,flat+r] }
            else if s < 3.*flat+2.*turn { corner(-flat,FRAC_PI_2+(s-3.*flat-turn)/r) }
            else { [-flat-r,4.*flat+2.*turn-s] };
        let top = SLOPE*x;
        let (mut lo,mut hi) = (top-10.,top);
        for _ in 0..100 { let m = 0.5*(lo+hi); if above([x,y,m]).1 > OVER { lo = m } else { hi = m } }
        [x,y,0.5*(lo+hi)]
    };
    let to = |far: &dyn Fn(V) -> f64,o: V,w: V| {
        let mut t = 0.;
        for _ in 0..400 { let d = far([0,1,2].map(|i| o[i]+t*w[i])); t += d; if d < 1e-12 || t > 50. { break } }
        t
    };
    // (summed between where the plan turns and where the ball passes over the foot's edge)
    let mut turns = vec![0.,flat,flat+turn,3.*flat+turn,3.*flat+2.*turn,4.*flat+2.*turn];
    let over = |s: f64| above(on(s)).0[1] != 0.;
    let end = turns[5];
    for k in 0..1000 {
        // (a hair in, off the middles of the sides, where the way there has no `y` of its own)
        let [mut lo,mut hi] = [k,k+1].map(|k| 1e-6+(end-2e-6)*k as f64/1000.);
        let first = over(lo);
        if first == over(hi) || on(0.5*(lo+hi))[0].abs() < 0.1 { continue }
        for _ in 0..60 { let m = 0.5*(lo+hi); if over(m) == first { lo = m } else { hi = m } }
        turns.push(0.5*(lo+hi));
    }
    turns.sort_by(f64::total_cmp);
    assert_eq!(turns.len(),10,"the ball passes over the foot's edge four times in a half: {turns:?}");
    2.*turns.windows(2).map(|s| rolled_over(&on,[s[0],s[1]],[&|p| within(p).0,&|p| above(p).0],
        [&|o,w| to(&|p| within(p).1,o,w),&|o,w| to(&|p| above(p).1,o,w)],OVER,&[],&[])).sum::<f64>()
}

/// **A contact crossing a seam that closes on itself** (#948, the Benchy's cabin roof at corners of 1 mm):
/// a post standing near a plinth's rim, its foot rounded, and the plinth's top rim rounded by a ball that
/// touches the foot along each side and the top itself at each corner. The foot is one sheet closing
/// round, a torus where the post is square to the top and fitted where it is not, its edge on the top one
/// closed curve. The rim was refused ("a sharp edge runs into a round's strip") at the vertex that edge
/// starts at, and the ball on the fitted one was read off it run on along its tangents from the line it
/// is joined along. That line under the ball's strip, off it at a corner, and at the strip's edge. Held
/// to the ball's sections.
#[test]
fn a_rim_whose_ball_crosses_a_seam_that_closes_on_itself_is_rounded() {
    use cad_kernel::recipe::plan::{Mode,Plan};
    use cad_kernel::recipe::{Body,Given,Lowered,Named,Node,Recipe,Rolled,Whole};
    let (z,x) = ([0.,0.,1.],[1.,0.,0.]);
    let (a,r) = (PLINTH,UPRIGHT);
    let at = |u: f64,v: f64| [u,v,0.];
    let arc = |c: V,from: f64| ProfileEdge::Arc {frame:Frame::new(c,z,x),r,span:Some([from,from+FRAC_PI_2])};
    let line = |p: V,q: V| ProfileEdge::Line {a:p,b:q};
    let plan = vec![
        line(at(-a+r,-a),at(a-r,-a)),arc(at(a-r,-a+r),-FRAC_PI_2),line(at(a,-a+r),at(a,a-r)),arc(at(a-r,a-r),0.),
        line(at(a-r,a),at(-a+r,a)),arc(at(-a+r,a-r),FRAC_PI_2),line(at(-a,a-r),at(-a,-a+r)),arc(at(-a+r,-a+r),PI)];
    let upright = prism(&Profile {names:vec![],origin:[0.;3],normal:z,loops:vec![plan]},-20.,20.).unwrap();
    let slope = SLOPE;
    for square in [true,false] {
        let want = taken_round_the_plinth(square);
        let stands = if square { Frame::new([0.;3],[-slope,0.,1.].map(|x| x/(1.+slope*slope).sqrt()),[1.,0.,slope]) } else { Frame::new([0.;3],z,x) };
        let side = vec![line([-30.,-30.,-30.],[30.,-30.,-30.]),line([30.,-30.,-30.],[30.,-30.,30.*slope]),
            line([30.,-30.,30.*slope],[-30.,-30.,-30.*slope]),line([-30.,-30.,-30.*slope],[-30.,-30.,-30.])];
        let under = prism(&Profile {names:vec![],origin:[0.,-30.,0.],normal:[0.,-1.,0.],loops:vec![side]},-60.,0.).unwrap();
        let plinth = named(combined(&upright,&under,Op::Common,0.).unwrap());
        for start in [0.,0.2,FRAC_PI_2/2.,1.5,PI] {
            let said = format!("a post square to the top {square}, the foot's edge from {start}");
            let (sin,cos) = f64::sin_cos(start);
            let from = stands.at([0.,0.,-5.]);
            let mut round = disc(from,stands.z,POLE);
            let turned = Frame::new(from,stands.z,sub(stands.at([cos,sin,0.]),stands.o));
            round.loops = vec![vec![ProfileEdge::Arc {frame:turned,r:POLE,span:None}]];
            let whole = named(combined(&plinth,&prism(&round,0.,30.).unwrap(),Op::Union,0.).unwrap());
            let on = stands.at([POLE*cos,POLE*sin,0.]);
            let foot = roll(&whole,[on[0],on[1],slope*on[0]],FOOT,tolerance(whole.size())).unwrap();
            let body = named(combined(&whole,&foot.piece,Op::Union,0.).unwrap());
            // the one ball rolled round the whole rim, asked of the recipe as a run of it (one whose
            // sections at its ends the contact crosses the uprights' seams off)
            let run = Rolled {at:[0.,PLINTH,0.],radius:OVER,flat:None,cuts:Vec::new(),kept:Vec::new(),wedge:Vec::new(),beside:false,
                whole:Some(Whole {within:[[-100.;3],[100.;3]],cuts:Vec::new()})};
            let lowered = Lowered {pieces:Vec::new(),corners:Vec::new(),rolled:vec![run],joins:Vec::new(),gaps:Vec::new(),
                stratum:Some(Body {stock:0,..Body::default()}),beyond:Vec::new()};
            let recipe = Recipe {root:1,nodes:vec![
                Named {id:0,name:"body".into(),said:None,node:Node::Given(Given::of(std::sync::Arc::new(body.clone())))},
                Named {id:1,name:"round".into(),said:None,node:Node::Lowered(lowered)}]};
            let piece = Plan::new(&recipe,Mode::Plain).unnamed().built().unwrap_or_else(|e| panic!("{said}: {e}"));
            let rounded = combined(&body,&piece,Op::Cut,0.).unwrap_or_else(|e| panic!("{said}: {e}"));
            rounded.check(1e-6).unwrap();
            let got = volume(&body)-volume(&rounded);
            assert!((got-want).abs() < 1e-5*want,"{said}: the rim takes {got}, the ball's sections {want}");
        }
    }
}

/// What the ball of `r` rolled along the edge of a wall cut square `up` short of where its rim's round
/// of `RIM` begins takes off the wall's section, and that times how far it stands out of the wall
/// (inward less than nought): between the outline — upright to `up`, the rim's arc past it — and the
/// ball, by heights `1 − cos θ` up from the cut, where both are smooth.
fn cut_under_a_rim(r: f64,up: f64) -> [f64;2] {
    // the ball inside the rim's circle, `r` from it and from the cut
    let c = ((RIM-r).powi(2)-(r-up).powi(2)).sqrt()-RIM;
    let top = up+RIM*(r-up)/(RIM-r);
    let outer = |z: f64| if z <= up { 0. } else { (RIM*RIM-(z-up).powi(2)).sqrt()-RIM };
    let mut out = [0.;2];
    let theta = |z: f64| ((r-z)/r).acos();
    for [a,b] in [[0.,theta(up)],[theta(up),theta(top)]] {
        let n = 2000;
        let h = (b-a)/n as f64;
        for i in 0..=n {
            let t = a+h*i as f64;
            let w = h/3.*if i == 0 || i == n { 1. } else if i%2 == 1 { 4. } else { 2. }*r*t.sin();
            let (x1,x0) = (outer(r*(1.-t.cos())),c+r*t.sin());
            out[0] += w*(x1-x0);
            out[1] += w*0.5*(x1*x1-x0*x0);
        }
    }
    out
}

/// **An edge whose ball's contact passes the end of the seam its crease crosses** (#948,
/// CADGenBench 238 cut flat): the housing cut square half a millimetre short of its rim's round, its
/// lower edge rounded by a ball of 1. At each of the edge's vertices the wall goes on tangent into the
/// corner's round across an upright seam, and the ball's contact stands in that seam's line — but
/// above where the seam ends, on the rim's rounds, faces of neither side. The ball rolls round the
/// whole loop on the faces it touches; what it takes off is the section between the outline and the
/// ball, along the walls and about each corner's axis (Pappus).
#[test]
fn an_edge_whose_contact_passes_the_end_of_its_seam_is_rounded_on_the_faces_beyond() {
    let (r,up) = (1.,0.5);
    let z = [0.,0.,1.];
    let foot = H-RIM-up;
    let below = named(prism(&disc([0.,0.,-1.],z,2.*A),0.,foot+1.).unwrap());
    let cut = named(combined(&housing(),&below,Op::Cut,0.).unwrap());
    let tol = tolerance(cut.size());
    let [area,moment] = cut_under_a_rim(r,up);
    let want = 4.*(A-R+B-R)*area+2.*PI*(R*area+moment);
    for at in [[0.,B,foot],[A-R+R*0.5f64.sqrt(),B-R+R*0.5f64.sqrt(),foot]] {
        let rolled = roll(&cut,at,r,tol).unwrap();
        let rounded = combined(&cut,&rolled.piece,Op::Cut,0.).unwrap();
        let took = volume(&cut)-volume(&rounded);
        assert!((took-want).abs() < 1e-5*want,"at {at:?}: took {took}, the closed form {want}");
    }
}

/// **A run along one piece of a curved side goes on along the others** (#948): a drum of two flush
/// lengths, a post out of its side over the line between them, its foot and its hole's mouth. The ball
/// rolls round the post as on the drum of one length, so a run named on one length is a stretch of a
/// loop that ends nowhere (`fillet::sheet_run`); named on both, or on a length the post stands wholly
/// on, it is the run asked for.
#[test]
fn a_run_on_one_length_of_a_drum_goes_on_round_the_other() {
    let length = |a: f64,z: f64| prism(&disc([0.,0.,a],[0.,0.,1.],20.),0.,z-a).unwrap();
    let post = prism(&disc([5.,0.,20.],[1.,0.,0.],5.),0.,30.).unwrap();
    for (op,out) in [(Op::Union,1.),(Op::Cut,-1.)] {
        let round = |drum: &Brep| {
            let whole = named(combined(drum,&post,op,0.).unwrap());
            let piece = roll(&whole,[20.,0.,25.],2.,tolerance(whole.size())).unwrap().piece;
            out*(volume(&combined(&whole,&piece,op,0.).unwrap())-volume(&whole))
        };
        let want = round(&named(length(0.,40.)));
        for part in [20.,22.,26.] {
            let drum = named(combined(&named(length(0.,part)),&named(length(part,40.)),Op::Union,0.).unwrap());
            let got = round(&drum);
            assert!(want > 1. && (got-want).abs() < 1e-7*want,"{op:?} parted at {part}: {got}, the whole's {want}");
            let whole = named(combined(&drum,&post,op,0.).unwrap());
            let tol = tolerance(whole.size());
            let on = |r: f64| (0..whole.faces().len()).filter(|&f| matches!(whole.faces()[f].surface,
                cad_kernel::geom::Surface::Cylinder(_,q) if (q-r).abs() < 1e-9)).collect::<Vec<_>>();
            let (sides,posts) = (on(20.),on(5.));
            assert_eq!(sides.len(),2);
            let between = |f: usize| -> Vec<usize> {
                let of = |g: usize| whole.faces()[g].loops.iter().flatten().map(|c| c.edge.index()).collect::<Vec<_>>();
                let theirs: Vec<usize> = posts.iter().flat_map(|&g| of(g)).collect();
                of(f).into_iter().filter(|e| theirs.contains(e)).collect()
            };
            let run = |b: &Brep,edges: &[usize],side: &[usize]| cad_kernel::fillet::sheet_run(b,edges,[side,&posts],tol);
            for &f in &sides {
                let edges = between(f);
                let want = (part < 25. && !edges.is_empty()).then(Vec::new);
                if !edges.is_empty() { assert_eq!(run(&whole,&edges,&[f]),want,"{op:?} parted at {part}, on one length"); }
            }
            let all: Vec<usize> = sides.iter().flat_map(|&f| between(f)).collect();
            assert_eq!(run(&whole,&all,&sides),None,"{op:?} parted at {part}, on both");
        }
    }
}
