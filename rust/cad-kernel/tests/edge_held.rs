//! **A fillet held by the edge its face ends at** (#1931): the foot of a wall lower than the ball
//! touches it.  The ball rolls on the floor and against the wall's top edge, its centre `R` from both —
//! for a straight edge along the floor a cylinder about a line, for a rim about an axis a torus, and a
//! canal where the edge comes up or goes across a barrel — and nothing of the fill stands past that edge.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism,revolve,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,Surface,V};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;
use std::f64::consts::TAU;
use crate::common::rounds::{composite,gauss_legendre};

/// The ball.
const R: f64 = 1.;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The prism on the polygon `at` of the plane `y = y0`, its `(x, z)`, over `long` of `y`.
fn bar(at: &[[f64;2]],y0: f64,long: f64) -> Brep {
    let n = at.len();
    let p = |i: usize| [at[i%n][0],y0,at[i%n][1]];
    let edges = (0..n).map(|i| ProfileEdge::Line {a:p(i),b:p(i+1)}).collect();
    prism(&Profile {origin:p(0),normal:[0.,1.,0.],loops:vec![edges],names:vec![]},0.,long).unwrap()
}

/// How far out the centre stands of a ball on the floor, held by an edge `h` up.
fn out(h: f64) -> f64 { (R*R-(R-h).powi(2)).sqrt() }

/// What lies under a ball on the floor whose centre is `d` out, from the wall to its touch: the
/// section of a fill held by an edge `h < R` up, `d = out(h)`.
fn under(d: f64) -> f64 { R*d-0.5*(d*(R*R-d*d).sqrt()+R*R*(d/R).asin()) }

/// The area of `b`'s faces on the plane through `o` looking against `n`, above `z`: a back bared in
/// the air past the wall.
fn bare_back(b: &Brep,o: V,n: V) -> f64 {
    let dot = |a: V,b: V| (0..3).map(|k| a[k]*b[k]).sum::<f64>();
    b.faces().iter().filter(|f| f.surface.kind() == "plane" && f.surface.implicit(o).abs() < 1e-6
        && dot(f.outward_gradient(o),n) < 0. && dot(f.outward_gradient(o),n).abs() > 1.-1e-9).map(|f| area(b,f)).sum()
}

/// `body` filled at `at`, checked, with no back bared on the wall's plane: the filled body, the piece. The
/// edge that holds the ball is one edge of the filled body wherever it does, cut nowhere along: no more
/// edges than the two had.
fn filled(body: &Brep,at: V,wall: Option<(V,V)>) -> (Brep,cad_kernel::fillet::Rolled) {
    let tol = tolerance(body.size());
    let round = roll(body,at,R,tol).unwrap();
    assert!(round.concave);
    let after = combined(body,&round.piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    assert!(after.edges().len() <= body.edges().len()+round.piece.edges().len(),"{} edges",after.edges().len());
    if let Some((o,n)) = wall { assert_eq!(bare_back(&after,o,n),0.); }
    (after,round)
}

/// **A straight wall lower than the ball's touch**, `h` high over the floor from end to end: the fill
/// is the prism under the cylinder about the line `R` up and `out(h)` off the wall, its volume the
/// section's times the length, from a sliver of a wall to one a hair under the touch.
#[test]
fn a_ball_rolls_along_the_top_edge_of_a_wall_lower_than_it_touches() {
    for h in [0.05,0.3,0.5,0.9,0.999] {
        let floor = block([-4.,0.,-2.],[6.,8.,0.]).unwrap();
        let body = named(combined(&floor,&block([-4.,0.,-1.],[0.,8.,h]).unwrap(),Op::Union,0.).unwrap());
        let (after,round) = filled(&body,[0.,4.,0.],Some(([0.,0.,0.],[1.,0.,0.])));
        let want = 8.*under(out(h));
        let got = volume(&after)-volume(&body);
        assert!((got-want).abs() < 1e-11*volume(&body),"{h}: {got}, {want}");
        let round_face = round.piece.faces().iter().find_map(|f| match &f.surface { Surface::Cylinder(f,r) => Some((f.o,*r)),_ => None });
        let (o,r) = round_face.expect("the ball's cylinder");
        assert!((r-R).abs() < 1e-12 && (o[0]-out(h)).abs() < 1e-12 && (o[2]-R).abs() < 1e-12,"{h}: {o:?} {r}");
    }
}

/// **A rim lower than the ball's touch, all the way round**: a boss `h` high on a plate, filled to its
/// rim by a torus, and a pocket's floor round a ring's inner rim; each its section turned (Pappus, the
/// section's first moment integrated).
#[test]
fn a_ball_rolls_round_the_rim_of_a_boss_lower_than_it_touches() {
    let rule = gauss_legendre(24);
    for h in [0.2,0.5,0.95] {
        let plate = block([-9.,-9.,-2.],[9.,9.,0.]).unwrap();
        let boss = prism(&disc([0.,0.,-1.],[0.,0.,1.],3.),0.,1.+h).unwrap();
        let body = named(combined(&plate,&boss,Op::Union,0.).unwrap());
        let d = out(h);
        // (`x = d sin²`-free: the arc leaves the floor tangent, no root at either end of `x`)
        let turned = |sign: f64,rho: f64| TAU*composite(&rule,0.,d,8,&|x: f64| (rho+sign*x)*(R-(R*R-(x-d).powi(2)).sqrt()));
        let (after,round) = filled(&body,[3.,0.,0.],None);
        let (got,want) = (volume(&after)-volume(&body),turned(1.,3.));
        assert!((got-want).abs() < 1e-10*volume(&body),"{h}: {got}, {want}");
        assert!(round.piece.faces().iter().any(|f| matches!(f.surface,Surface::Torus(_,big,r) if (big-3.-d).abs() < 1e-12 && (r-R).abs() < 1e-12)),"{h}");
        let ring = combined(&prism(&disc([0.,0.,-1.],[0.,0.,1.],7.),0.,1.+h).unwrap(),
            &prism(&disc([0.,0.,-2.],[0.,0.,1.],5.),0.,4.).unwrap(),Op::Cut,0.).unwrap();
        let body = named(combined(&plate,&ring,Op::Union,0.).unwrap());
        let (after,_) = filled(&body,[5.,0.,0.],None);
        let (got,want) = (volume(&after)-volume(&body),turned(-1.,5.));
        assert!((got-want).abs() < 1e-10*volume(&body),"inside {h}: {got}, {want}");
    }
}

/// What lies under the balls rolled along a wall whose top is `top(y)` up, over `y` in `[0, long]`:
/// each ball on the floor, its centre `depth(y)` out, run on past the ends, and under their envelope —
/// at each `(x, y)` the least height of any ball there.
fn under_envelope(depth: &dyn Fn(f64) -> f64,far: f64,y: [f64;2],breaks: &[f64]) -> f64 {
    let rule = gauss_legendre(12);
    // the lowest point of any ball over (x, y): a scan, then golden sections about it
    let low = |x: f64,y: f64| -> f64 {
        let f = |t: f64| { let h = R*R-(x-depth(t)).powi(2)-(y-t).powi(2); if h > 0. { R-h.sqrt() } else { R } };
        const N: usize = 80;
        let at = |i: usize| y-R+2.*R*i as f64/N as f64;
        let i = (0..=N).min_by(|&a,&b| f(at(a)).total_cmp(&f(at(b)))).unwrap();
        let (mut lo,mut hi) = (at(i.saturating_sub(1)),at((i+1).min(N)));
        let g = (5f64.sqrt()-1.)/2.;
        for _ in 0..70 { let (a,b) = (hi-g*(hi-lo),lo+g*(hi-lo)); if f(a) < f(b) { hi = b } else { lo = a } }
        f(0.5*(lo+hi)).min(f(at(i)))
    };
    // where the floor is left: the centre's farthest out there, `low` nought past it
    // (read in the root of `x`: on the wall itself the ball leaves it upright)
    let row = |y: f64| composite(&rule,0.,far.min(depth(y)).sqrt(),6,&|s| 2.*s*low(s*s,y));
    let mut ys = vec![y[0]];
    ys.extend(breaks);
    ys.push(y[1]);
    ys.windows(2).map(|w| composite(&rule,w[0],w[1],8,&row)).sum()
}

/// **A wall whose top comes up past the touch**: held by the sloping edge where that is lower than the
/// ball touches the wall and by the wall beyond, to an end where it is low and one where it is high;
/// one whose top is low from end to end; and one low in its middle alone.  The edge leans, so the ball
/// touches it at the foot of its centre there: its centre `d` out stands `√(R² − e²)` off the wall's
/// plane, `e` the centre's distance from the edge in it.
#[test]
fn a_ball_rolls_from_the_wall_onto_its_edge_where_the_wall_comes_down() {
    let long = 10.;
    let build = |tops: &[[f64;2]]| {
        let floor = block([-4.,0.,-2.],[6.,long,0.]).unwrap();
        let mut at = vec![[0.,-1.],[long,-1.]];
        at.extend(tops.iter().rev());
        let p = |[y,z]: [f64;2]| [-4.,y,z];
        let n = at.len();
        let edges = (0..n).map(|i| ProfileEdge::Line {a:p(at[i]),b:p(at[(i+1)%n])}).collect();
        let wall = prism(&Profile {origin:p(at[0]),normal:[1.,0.,0.],loops:vec![edges],names:vec![]},0.,4.).unwrap();
        named(combined(&floor,&wall,Op::Union,0.).unwrap())
    };
    // (the centre against the line `z = h0 + m y`, or against the wall where its foot there is below it)
    let against = |h0: f64,m: f64| move |y: f64| {
        let e = (h0+m*y-R)/(1.+m*m).sqrt();
        if e >= 0. { R } else { (R*R-e*e).max(0.).sqrt() }
    };
    for (h0,h1) in [(0.5,3.),(0.3,0.8)] {
        let m = (h1-h0)/long;
        let body = build(&[[0.,h0],[long,h1]]);
        let (after,_) = filled(&body,[0.,5.,0.],Some(([0.,0.,0.],[1.,0.,0.])));
        let meets = (R-h0)/m;
        let breaks: Vec<f64> = [meets].into_iter().filter(|&y| y < long).collect();
        let want = under_envelope(&against(h0,m),R,[0.,long],&breaks);
        let got = volume(&after)-volume(&body);
        assert!((got-want).abs() < 1e-5,"{h0} to {h1}: {got}, {want}");
    }
    // low in its middle alone: a wall 3 high scooped out by a cylinder of 6 down to 0.4, the ball held
    // by the scoop's edge where its centre, at the height 1, stands over the scoop by `e`
    let wall = build(&[[0.,3.],[long,3.]]);
    let scoop = prism(&disc([0.,5.,6.4],[1.,0.,0.],6.),-5.,1.).unwrap();
    let body = named(combined(&wall,&scoop,Op::Cut,0.).unwrap());
    let scooped = |y: f64| {
        let e = 6.-(y-5.).hypot(6.4-R);
        if e <= 0. { R } else { (R*R-e*e).max(0.).sqrt() }
    };
    let (after,_) = filled(&body,[0.,5.,0.],Some(([0.,0.,0.],[1.,0.,0.])));
    let w = (36.-5.4f64.powi(2)).sqrt();
    let want = under_envelope(&scooped,R,[0.,long],&[5.-w,5.,5.+w]);
    let got = volume(&after)-volume(&body);
    assert!((got-want).abs() < 1e-5,"scooped: {got}, {want}");
}

/// What lies under a ball resting on two edges, one `h` up the wall and one `a` out along the floor: the
/// triangle between the edges and the corner, less the arc's bulge into it.
fn between(a: f64,h: f64) -> f64 {
    let half = (0.5*a.hypot(h)/R).asin();
    0.5*a*h-R*R*(half-half.sin()*half.cos())
}

/// **Two edges hold the ball at once** (#1957): a wall `h` high on a ledge `a` wide, both nearer than the ball
/// touches them, filled under the cylinder `R` from either edge; and where the ball the wall's edge holds
/// stands near enough the wall to touch the ledge within it, by that edge alone, and the other way about.
#[test]
fn a_ball_rests_on_a_walls_top_and_its_ledges_edge_at_once() {
    for (a,h,want) in [(0.5,0.5,between(0.5,0.5)),(0.3,0.6,between(0.3,0.6)),(0.95,0.8,between(0.95,0.8)),
        (0.05,0.05,between(0.05,0.05)),(0.9,0.3,under(out(0.3))),(0.2,0.9,under(out(0.2)))] {
        let floor = block([-4.,0.,-2.],[a,8.,0.]).unwrap();
        let body = named(combined(&floor,&block([-4.,0.,-1.],[0.,8.,h]).unwrap(),Op::Union,0.).unwrap());
        let (after,round) = filled(&body,[0.,4.,0.],Some(([0.,0.,0.],[1.,0.,0.])));
        assert_eq!(bare_back(&after,[0.,0.,0.],[0.,0.,1.]),0.,"{a} {h}");
        let got = volume(&after)-volume(&body);
        assert!((got-8.*want).abs() < 1e-11*volume(&body),"{a} {h}: {got}, {}",8.*want);
        assert!(round.piece.faces().iter().any(|f| matches!(f.surface,Surface::Cylinder(_,r) if (r-R).abs() < 1e-12)),"{a} {h}");
    }
}

/// **And all the way round**: a boss `h` high on a flange `a` wider, its foot a torus resting on both rims.
#[test]
fn a_ball_rests_on_a_bosss_rim_and_its_flanges_at_once() {
    let rule = gauss_legendre(24);
    for (a,h) in [(0.5,0.5),(0.3,0.6),(0.7,0.4)] {
        let flange = prism(&disc([0.,0.,-2.],[0.,0.,1.],3.+a),0.,2.).unwrap();
        let boss = prism(&disc([0.,0.,-1.],[0.,0.,1.],3.),0.,1.+h).unwrap();
        let body = named(combined(&flange,&boss,Op::Union,0.).unwrap());
        let (after,round) = filled(&body,[3.,0.,0.],None);
        // (the centre: out from the middle of the two edges, square to the line between them)
        let (long,up) = (a.hypot(h),(R*R-0.25*(a*a+h*h)).sqrt());
        let c = [0.5*a+up*h/long,0.5*h+up*a/long];
        let want = TAU*composite(&rule,0.,a,8,&|x: f64| (3.+x)*(c[1]-(R*R-(x-c[0]).powi(2)).sqrt()));
        let got = volume(&after)-volume(&body);
        assert!((got-want).abs() < 1e-10*volume(&body),"{a} {h}: {got}, {want}");
        assert!(round.piece.faces().iter().any(|f| matches!(f.surface,Surface::Torus(_,big,r) if (big-3.-c[0]).abs() < 1e-12 && (r-R).abs() < 1e-12)),"{a} {h}");
    }
}

/// **From one edge to both to the other** (#1957): a wall coming up from 0.1 to 1.6 on a ledge 0.6 wide.  The
/// ball rests on the wall's edge alone while that holds it within the ledge, then on the two, then on the
/// ledge's edge and the wall, each given way to where the next ball touches what it rests on; and a wall and a
/// ledge both narrowing, the two edges holding it from end to end.  Each ball's centre is found from
/// its distances to the wall as far as it reaches and to the ledge, and the fill is what lies under them.
#[test]
fn a_ball_goes_from_one_edge_onto_two_and_onto_the_other() {
    let long = 10.;
    let side = |at: [[f64;2];4],o: &dyn Fn([f64;2]) -> V,n: V,far: f64| {
        let edges = (0..4).map(|i| ProfileEdge::Line {a:o(at[i]),b:o(at[(i+1)%4])}).collect();
        prism(&Profile {origin:o(at[0]),normal:n,loops:vec![edges],names:vec![]},0.,far).unwrap()
    };
    let rule = gauss_legendre(12);
    for ([h0,h1],[a0,a1]) in [([0.1,1.6],[0.6,0.6]),([0.5,0.7],[0.7,0.4])] {
        let wall = side([[0.,-1.],[long,-1.],[long,h1],[0.,h0]],&|[y,z]| [-4.,y,z],[1.,0.,0.],4.);
        let ledge = side([[-4.,0.],[a0,0.],[a1,long],[-4.,long]],&|[x,y]| [x,y,-2.],[0.,0.,1.],2.);
        let body = named(combined(&ledge,&wall,Op::Union,0.).unwrap());
        let (after,_) = filled(&body,[0.,5.,0.],Some(([0.,0.,0.],[1.,0.,0.])));
        assert_eq!(bare_back(&after,[0.,0.,0.],[0.,0.,1.]),0.);
        // how far off a side's plane the centre stands, `t` up it at `y`: the radius, or held by its edge, the
        // line `s0 + m y`, `e` past it
        let off = |s0: f64,s1: f64| move |t: f64,y: f64| { let m = (s1-s0)/long; let e = ((t-s0-m*y)/(1.+m*m).sqrt()).max(0.); (R*R-e*e).max(0.).sqrt() };
        let (wall,floor) = (off(h0,h1),off(a0,a1));
        let centre = |y: f64| -> [f64;2] {
            let f = |x: f64| wall(floor(x,y),y)-x;
            let (mut lo,mut hi) = (0.,R);
            for _ in 0..60 { let m = 0.5*(lo+hi); if f(m) > 0. { lo = m } else { hi = m } }
            [lo,floor(lo,y)]
        };
        // the lowest point of any ball over (x, y), and how far out the fill goes there
        let balls: Vec<(f64,[f64;2])> = (-400..=2400).map(|i| i as f64*long/2000.).map(|y| (y,centre(y))).collect();
        let low = |x: f64,y: f64| -> f64 {
            let f = |t: f64,c: [f64;2]| { let q = R*R-(x-c[0]).powi(2)-(y-t).powi(2); if q > 0. { c[1]-q.sqrt() } else { f64::INFINITY } };
            let i = (1..balls.len()-1).filter(|&i| (balls[i].0-y).abs() < R)
                .min_by(|&a,&b| f(balls[a].0,balls[a].1).total_cmp(&f(balls[b].0,balls[b].1))).unwrap();
            let (mut lo,mut hi) = (balls[i-1].0,balls[i+1].0);
            let g = (5f64.sqrt()-1.)/2.;
            for _ in 0..40 { let (a,b) = (hi-g*(hi-lo),lo+g*(hi-lo)); if f(a,centre(a)) < f(b,centre(b)) { hi = b } else { lo = a } }
            let t = 0.5*(lo+hi);
            f(t,centre(t)).min(centre(y)[1]).max(0.)
        };
        let row = |y: f64| { let m = (a1-a0)/long;
            composite(&rule,0.,centre(y)[0].min(a0+m*y).sqrt(),4,&|s: f64| 2.*s*low(s*s,y)) };
        // (parted where the ball changes what it rests on: `h = 0.2`, where the wall's ball is 0.6 out, and
        // where it stands `√(1 − 0.4²)` up)
        let m = (h1-h0)/long;
        let mut ys = vec![0.];
        if a0 == a1 { ys.extend([0.2,(R*R-(R-a0).powi(2)).sqrt()].map(|h| (h-h0)/m)); }
        ys.push(long);
        let want: f64 = ys.windows(2).map(|w| composite(&rule,w[0],w[1],4,&row)).sum();
        let got = volume(&after)-volume(&body);
        assert!((got-want).abs() < 1e-5,"{h0} to {h1}: {got}, {want}");
    }
}

/// **An end across a barrel** (#1931): a bar 8 wide whose end stands over a barrel of 40, its top edge
/// 0.5 over the barrel's middle and 0.7 over it at the corners. A ball of 2 touches the barrel and that
/// edge all along: its centre `(d, y, 40.5 + e)`, `y² + (40.5 + e)² = 42²` and `d² + e² = 4`.
#[test]
fn a_ball_rolls_along_an_edge_across_a_barrel() {
    let r = 2.;
    let barrel = prism(&disc([0.,0.,0.],[1.,0.,0.],40.),0.,40.).unwrap();
    let wall = block([2.,-4.,20.],[20.,4.,40.5]).unwrap();
    let body = named(combined(&barrel,&wall,Op::Union,0.).unwrap());
    let tol = tolerance(body.size());
    let round = roll(&body,[20.,0.,40.],r,tol).unwrap();
    let [a,z] = round.spine.domain();
    for i in 0..=400 {
        let p = round.spine.point(a+(z-a)*i as f64/400.);
        let (to_edge,to_barrel) = ((p[0]-20.).hypot(p[2]-40.5),p[1].hypot(p[2])-40.);
        assert!((to_edge-r).abs() < 1e-7 && (to_barrel-r).abs() < 1e-7,"{p:?}: {to_edge} {to_barrel}");
    }
    let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    assert_eq!(bare_back(&after,[20.,0.,40.5],[1.,0.,0.]),0.);
    // the fill between the planes `y = ±4`: over each point of the barrel's developed strip, out
    // along `x`, what lies under the balls — read down its rows of `x` at each `(y, z)`
    let rule = gauss_legendre(16);
    let centre = |y: f64| { let h = (42f64.powi(2)-y*y).sqrt(); let e = h-40.5; ((r*r-e*e).sqrt(),h) };
    // how far out the fill reaches at (y, z): to the nearest ball's near side
    let near = |y: f64,z: f64| -> f64 {
        let f = |t: f64| { let (d,h) = centre(t); let s = r*r-(y-t).powi(2)-(z-h).powi(2); if s > 0. { d-s.sqrt() } else { d-s } };
        const N: usize = 80;
        let at = |i: usize| y-r+2.*r*i as f64/N as f64;
        let i = (0..=N).min_by(|&a,&b| f(at(a)).total_cmp(&f(at(b)))).unwrap();
        let (mut lo,mut hi) = (at(i.saturating_sub(1)),at((i+1).min(N)));
        let g = (5f64.sqrt()-1.)/2.;
        for _ in 0..70 { let (a,b) = (hi-g*(hi-lo),lo+g*(hi-lo)); if f(a) < f(b) { hi = b } else { lo = a } }
        f(0.5*(lo+hi)).min(f(at(i)))
    };
    // (`z = foot + s²`: the fill leaves the barrel tangent, a square root in `z`)
    let row = |y: f64| { let foot = (1600.-y*y).sqrt();
        composite(&rule,0.,(40.5-foot).sqrt(),6,&|s: f64| 2.*s*near(y,foot+s*s).clamp(0.,2.*r)) };
    let want = composite(&rule,-4.,4.,8,&row);
    let got = volume(&after)-volume(&body);
    assert!((got-want).abs() < 1e-5,"{got}, {want}");
}

/// **An end leaning over a barrel, and one a hair lower at its corners than the ball touches it** (#1957): a
/// bar 8 wide over a barrel of 40, its end from `foot` on the axis up to an edge 0.5 over the barrel's middle
/// and 0.7005 over it at the corners, cut off at the bar's sides.  The edge holds a ball of 0.705 to just past
/// those corners, where it would touch the end's plane again before its own section has left the run; and
/// against an end at 64° a ball of 1 or 2 touches it more than its own radius above the edge.  Each ball's
/// centre is on the cylinder `r` off the barrel, and `r` from the edge or, where it touches the end under
/// that, from the end; the fill is read along rows of `x` from the end out to the nearest ball.
#[test]
fn a_ball_held_by_an_edge_across_a_barrel_is_rolled_past_its_end() {
    let barrel = prism(&disc([0.,0.,0.],[1.,0.,0.],40.),0.,60.).unwrap();
    let rule = gauss_legendre(16);
    let (top,h) = (30.,40.5);
    for (lean,r) in [(0.,0.702),(0.,0.705),(0.,0.75),(20.,0.6),(20.,1.),(20.,2.),(-10.,1.)] {
        // (the end through (top, h), `lean` back at the axis; the bar's polygon from well inside the barrel)
        let foot = |z: f64| top-lean*(h-z)/h;
        let wall = bar(&[[5.,10.],[foot(10.),10.],[top,h],[5.,h]],-4.,8.);
        let body = named(combined(&barrel,&wall,Op::Union,0.).unwrap());
        let tol = tolerance(body.size());
        let round = roll(&body,[foot(40.),0.,40.],r,tol).unwrap_or_else(|e| panic!("{lean} {r}: {e}"));
        let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
        after.check(10.*tol).unwrap();
        let long = h.hypot(lean);
        let (up,out) = ([lean/long,h/long],[h/long,-lean/long]);
        assert_eq!(bare_back(&after,[top,0.,h],[out[0],0.,out[1]]),0.,"{lean} {r}");
        let centre = |y: f64| {
            let z = ((40.+r).powi(2)-y*y).sqrt();
            let x = top+(r-(z-h)*out[1])/out[0];
            (if (x-top)*up[0]+(z-h)*up[1] > 0. { top+(r*r-(z-h).powi(2)).sqrt() } else { x },z)
        };
        let near = |y: f64,z: f64| -> f64 {
            let f = |t: f64| { let (d,k) = centre(t); let s = r*r-(y-t).powi(2)-(z-k).powi(2); if s > 0. { d-s.sqrt() } else { d-s } };
            const N: usize = 80;
            let at = |i: usize| y-r+2.*r*i as f64/N as f64;
            let i = (0..=N).min_by(|&a,&b| f(at(a)).total_cmp(&f(at(b)))).unwrap();
            let (mut lo,mut hi) = (at(i.saturating_sub(1)),at((i+1).min(N)));
            let g = (5f64.sqrt()-1.)/2.;
            for _ in 0..60 { let (a,b) = (hi-g*(hi-lo),lo+g*(hi-lo)); if f(a) < f(b) { hi = b } else { lo = a } }
            f(0.5*(lo+hi)).min(f(at(i)))-foot(z)
        };
        let row = |y: f64| { let foot = (1600.-y*y).sqrt();
            composite(&rule,0.,(h-foot).sqrt(),4,&|s: f64| 2.*s*near(y,foot+s*s).max(0.)) };
        let want = 2.*composite(&rule,0.,4.,4,&row);
        let got = volume(&after)-volume(&body);
        assert!((got-want).abs() < 1e-5,"{lean} {r}: {got}, {want}");
    }
}

/// **Round a corner the edge comes down about** (#1931, the issue's rib): a bar 8 wide standing on a
/// cone coming down from 30 to 20 over 40, its top's edges rounded by 2, its end 2.5 over the cone in the
/// middle and 0.86 at its corners, filled by a ball of 2. In the middle the ball touches the end; nearer
/// the corners it is held by the quarter circles the top's rounds leave, and it swings off the end round
/// them, its centre past the corner while it still touches the edge, until its touch on the cone is back
/// at the end's plane. Each ball's centre is found here from its distance to the end's outline,
/// and the fill is what no such ball reaches, integrated down rows square to the end.
#[test]
fn a_ball_swings_round_the_corner_its_edge_comes_down_about() {
    let (r,end) = (2.,90.);
    let at = [[60.,0.],[100.,0.],[100.,20.],[60.,30.]];
    let p = |[x,z]: [f64;2]| [x,0.,z];
    let edges = (0..4).map(|i| ProfileEdge::Line {a:p(at[i]),b:p(at[(i+1)%4])}).collect();
    let cone = revolve(&Profile {origin:p(at[0]),normal:[0.,-1.,0.],loops:vec![edges],names:vec![]},[0.;3],[1.,0.,0.],TAU).unwrap();
    let mut wall = named(block([70.,-4.,10.],[end,4.,25.]).unwrap());
    for y in [-4.,4.] {
        let cut = roll(&wall,[80.,y,25.],r,tolerance(wall.size())).unwrap();
        wall = named(combined(&wall,&cut.piece,Op::Cut,0.).unwrap());
    }
    let body = named(combined(&cone,&wall,Op::Union,0.).unwrap());
    let tol = tolerance(body.size());
    let round = roll(&body,[end,0.,22.5],r,tol).unwrap();
    // the cone at `x`, its slope's unit normal, and how far from the axis a ball on it stands at `x`
    let on = |x: f64| 20.+(100.-x)/4.;
    let steep = 17f64.sqrt()/4.;
    let off = |c: V| c[1].hypot(c[2])-on(c[0])-r*steep;
    // the balls: at each angle about the cone's axis, out from the end as far as one on the cone stands
    // the radius from the end's outline, or from its plane
    let outline = |y: f64,z: f64| {
        let (a,b) = (y.abs()-2.,z-23.);
        if a > 0. && b > 0. { (a.hypot(b)-2.).max(0.) } else { (a-2.).max(b-2.).max(0.) }
    };
    let mut balls: Vec<V> = Vec::new();
    for i in -12000..=12000 {
        let a = 0.3*i as f64/12000.;
        let at = |x: f64| { let h = on(x)+r*steep; [x,h*a.sin(),h*a.cos()] };
        let short = |x: f64| { let c = at(x); (x-end).hypot(outline(c[1],c[2])) < r };
        if !short(end) { continue }
        let (mut lo,mut hi) = (end,end+r);
        for _ in 0..60 { let m = 0.5*(lo+hi); if short(m) { lo = m } else { hi = m } }
        // (to where its touch on the cone comes back to the end)
        if hi-r*0.25/steep >= end { balls.push(at(hi)) }
    }
    // the spine runs through them
    let [a,z] = round.spine.domain();
    for i in 0..=300 {
        let p = round.spine.point(a+(z-a)*i as f64/300.);
        let near = balls.iter().map(|c| (0..3).map(|k| (c[k]-p[k]).powi(2)).sum::<f64>().sqrt()).fold(f64::MAX,f64::min);
        assert!(near < 0.01 && off(p).abs() < 1e-7,"{p:?}: {near} {}",off(p));
    }
    let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
    after.check(10.*tol).unwrap();
    assert!(after.edges().len() <= body.edges().len()+round.piece.edges().len(),"{} edges",after.edges().len());
    // the ways from each ball to its touches, on the end's outline and on the cone
    let touches = |c: V| {
        let (a,b) = (c[1].abs()-2.,c[2]-23.);
        let (y,z) = if a > 0. && b > 0. && a.hypot(b) > 2. { (2.+2.*a/a.hypot(b),23.+2.*b/a.hypot(b)) } else { (c[1].abs().min(4.),c[2].min(25.)) };
        let h = c[1].hypot(c[2]);
        [[end-c[0],y*c[1].signum()-c[1],z-c[2]],[0.25,c[1]/h,c[2]/h].map(|n| -r*n/steep)]
    };
    let dot = |a: V,b: V| (0..3).map(|k| a[k]*b[k]).sum::<f64>();
    // along the row at `(y, z)` from the end or the cone out to the first ball, where that is met
    // between its two touches
    let row = |y: f64,z: f64| {
        let first = balls.iter().filter_map(|c| {
            let s = r*r-(y-c[1]).powi(2)-(z-c[2]).powi(2);
            (s > 0.).then(|| (c[0]-s.sqrt(),c))
        }).min_by(|a,b| a.0.total_cmp(&b.0));
        let from = end.max(100.-4.*(y.hypot(z)-20.));
        first.filter(|&(x,c)| {
            let (w,[e,t]) = ([x-c[0],y-c[1],z-c[2]],touches(*c));
            let (ee,tt,et,we,wt) = (dot(e,e),dot(t,t),dot(e,t),dot(w,e),dot(w,t));
            we*tt-wt*et >= -1e-6 && wt*ee-we*et >= -1e-6
        }).map_or(0.,|(x,_)| (x-from).max(0.))
    };
    let rule = gauss_legendre(6);
    let column = |y: f64| {
        let [low,foot] = [22.1f64,22.5].map(|h| (h*h-y*y).sqrt());
        composite(&rule,low,foot,4,&|z| row(y,z))+composite(&rule,0.,1.6,6,&|s: f64| 2.*s*row(y,foot+s*s))
    };
    let want = composite(&rule,-4.,4.,8,&column);
    let (got,added) = (volume(&round.piece),volume(&after)-volume(&body));
    assert!((got-want).abs() < 1e-4 && (added-want).abs() < 1e-3,"{got}, {added}, {want}");
    // nothing stands past the end but the ball's own sliver beside each corner, where it swings round and
    // touches the edge short of it: 0.05 wide
    let bared = bare_back(&after,[end,0.,24.],[1.,0.,0.]);
    assert!(bared < 0.05,"{bared}");
}

/// A convex edge's round is as it was: a ball inside the material whose wall ends all along under its
/// touch is refused by that wall.
#[test]
fn a_convex_edge_under_a_wall_too_low_all_along_is_refused_still() {
    let body = named(bar(&[[-4.,0.],[0.,0.],[0.,0.5],[3.,0.5],[3.,4.],[-4.,4.]],0.,8.));
    let Err(why) = roll(&body,[0.,4.,0.],R,tolerance(body.size())) else { panic!("rolled") };
    assert!(why.to_string().contains("can hold"),"{why}");
}

/// **A hole's mouth in a wall holds the ball by the rim under it alone**: its middle over the ball's
/// touch, the ball rests on the rim below, the wall whole between that and the floor; its middle under the
/// touch, the rim over the mouth is the nearer, and a fill held by it would hang across the mouth: refused.
#[test]
fn a_ball_rests_on_the_rim_under_a_holes_mouth_and_not_over_it() {
    let wall = combined(&block([0.,-5.,-2.],[20.,5.,0.]).unwrap(),&block([0.,0.,-1.],[20.,5.,5.]).unwrap(),Op::Union,0.).unwrap();
    let holed = |z: f64| {
        let rim = ProfileEdge::Arc {frame:Frame::new([10.,-1.,z],[0.,1.,0.],[1.,0.,0.]),r:0.5,span:None};
        let bore = prism(&Profile {origin:[10.,-1.,z],normal:[0.,1.,0.],loops:vec![vec![rim]],names:vec![]},0.,7.).unwrap();
        named(combined(&wall,&bore,Op::Cut,0.).unwrap())
    };
    let body = holed(1.2);
    let (after,_) = filled(&body,[10.,0.,0.],Some(([10.,0.,1.],[0.,-1.,0.])));
    // (the centre over `x` is off the mouth's edge by the way from its foot there, `0.2` under the middle)
    let depth = |x: f64| { let over = (0.5-(x-10.).hypot(0.2)).max(0.); (R*R-over*over).sqrt() };
    let want = under_envelope(&depth,R,[0.,20.],&[10.-0.21f64.sqrt(),10.,10.+0.21f64.sqrt()]);
    let got = volume(&after)-volume(&body);
    assert!((got-want).abs() < 1e-4,"{got}, {want}");
    let why = roll(&holed(0.8),[10.,0.,0.],R,tolerance(body.size())).err().expect("a fill across a hole's mouth").msg;
    assert!(why.contains("larger than `face"),"{why}");
}

/// A foot cut in three by two slots, each run ending on a slot's round end and the slot's straight side
/// past it: the ball is cut off by both, as it was, and by the round end alone would roll on for ever, no
/// section of it within the slot.  What is built is sound.
#[test]
fn a_run_ending_on_a_slots_round_end_is_cut_off_by_its_sides() {
    let join = |a: Brep,b: Brep,op: Op| combined(&a,&b,op,0.).unwrap();
    let mut body = join(block([0.,-20.,0.],[6.,20.,60.]).unwrap(),block([5.,-20.,0.],[28.,20.,6.]).unwrap(),Op::Union);
    for y in [-12.,12.] {
        body = join(body,block([7.5,y-1.7,-1.],[22.,y+1.7,7.]).unwrap(),Op::Cut);
        for x in [7.5,22.] { body = join(body,prism(&disc([x,y,0.],[0.,0.,1.],1.7),-1.,7.).unwrap(),Op::Cut); }
    }
    let body = named(body);
    for r in [1.8,2.,3.] {
        for y in [0.,18.] {
            let round = roll(&body,[6.,y,6.],r,tolerance(body.size()));
            if let Ok(x) = round { combined(&body,&x.piece,Op::Union,0.).unwrap().check(1e-5).unwrap(); }
        }
    }
}

/// **A ledge before a taller wall**: held by the ledge's edge, the ball's centre stands `out(h)` off it and
/// so `out(h)+back` off the wall set `back` behind it; built where that is no less than the ball, and
/// refused by that wall's name where it would stand in it — straight, and turned about an axis.
#[test]
fn a_ball_held_by_a_ledge_stands_clear_of_a_wall_behind_it() {
    let h = 0.1;
    for (back,clear) in [(0.3,false),(1.-out(h)-1e-3,false),(1.-out(h)+1e-3,true),(0.8,true)] {
        let wall = [[-4.,-2.],[6.,-2.],[6.,0.],[0.,0.],[0.,h],[-back,h],[-back,6.],[-4.,6.]];
        let straight = named(bar(&wall,0.,8.));
        let p = |i: usize| [6.+wall[i%8][0],0.,wall[i%8][1]];
        let edges = (0..8).map(|i| ProfileEdge::Line {a:p(i),b:p(i+1)}).collect();
        let turned = named(revolve(&Profile {origin:p(0),normal:[0.,-1.,0.],loops:vec![edges],names:vec![]},
            [0.;3],[0.,0.,1.],TAU).unwrap());
        for (body,at) in [(straight,[0.,4.,0.]),(turned,[6.,0.,0.])] {
            if clear { filled(&body,at,None); continue }
            let why = roll(&body,at,R,tolerance(body.size())).unwrap_err().to_string();
            assert!(why.contains("held by its edge it would stand in"),"{back}: {why}");
        }
    }
}
