//! **A ball rolled on a sheet** (`brep::fillet::roll` where a face is a B-spline sheet): the ball's
//! centre stands off the sheet by its radius, and a sheet's offset has no closed form, so it is
//! read by the sheet's signed distance (`Surface::parallel`, `Surface::Offset`) — on the sheet
//! run on past its domain along its tangents (`Net::run_on`), where the ball rolls on past a face's
//! edge.
//! Each property is held to what it says, and the round of brep-bench's
//! fillet/bezier-dome-one-edge to its volume integrated here from the patch alone, section by
//! section, sharing nothing with the kernel but the patch's heights.
use crate::common::rounds::{add,cross,dot,gauss_legendre,norm,scale,sub,unit};
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{kept,lofted,prism,revolve,Profile,ProfileEdge};
use cad_kernel::fillet::{flat_along,roll};
use cad_kernel::geom::{tolerance,Curve,Frame,Surface,V};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use std::sync::Arc;

/// Row i at x = 20i/3, column j at y = 20j/3: the heights of brep-bench's nurbs/bezier-dome.
const HEIGHTS: [[f64;4];4] = [[4.,6.,7.,5.],[6.,14.,12.,7.],[5.,13.,16.,8.],[3.,6.,8.,6.]];
const SIDE: f64 = 20.;

fn clamped(d: usize) -> Vec<f64> { [vec![0.;d+1],vec![1.;d+1]].concat() }

/// The dome itself: `x = 20u`, `y = 20v`.
fn dome() -> Net {
    Net::of(3,3,clamped(3),clamped(3),(0..4).map(|i| (0..4).map(|j| [SIDE*i as f64/3.,SIDE*j as f64/3.,HEIGHTS[i][j]]).collect()).collect(),None)
}

/// The block on the square under the dome, as brep-bench builds it: lofted along x, its section
/// walked round counter-clockwise about +x (floor, the side y = 20, the dome back to y = 0, the
/// side y = 0), each face a net cubic along x, capped by the planes x = 0 and x = 20.
fn domed_block() -> Brep {
    let x = |i: usize| SIDE*i as f64/3.;
    let net = |du: usize,rows: &dyn Fn(usize) -> [V;4]| Net::of(du,3,clamped(du),clamped(3),(0..=du).map(|k| rows(k).to_vec()).collect(),None);
    let floor = |y: f64| move |i: usize| [x(i),y,0.];
    let edge = |j: usize| move |i: usize| [x(i),SIDE*j as f64/3.,HEIGHTS[i][j]];
    let row = |f: &dyn Fn(usize) -> V| -> [V;4] { std::array::from_fn(f) };
    let nets = vec![
        net(1,&|k| if k == 0 { row(&floor(0.)) } else { row(&floor(SIDE)) }),
        net(1,&|k| if k == 0 { row(&floor(SIDE)) } else { row(&edge(3)) }),
        net(3,&|k| row(&edge(3-k))),
        net(1,&|k| if k == 0 { row(&edge(0)) } else { row(&floor(0.)) }),
    ];
    lofted([0.;3],[1.,0.,0.],[0.,SIDE],vec![nets]).unwrap()
}

/// The root of `f` by the secant method from `a` and `b`.
fn secant(f: impl Fn(f64) -> f64,mut a: f64,mut b: f64) -> f64 {
    for _ in 0..100 {
        let (fa,fb) = (f(a),f(b));
        if fb == fa { break }
        (a,b) = (b,b-fb*(b-a)/(fb-fa));
        if (b-a).abs() < 1e-15 { break }
    }
    b
}

/// **A sheet's offset stands its distance off the sheet along its normal, past its domain too**:
/// its points are the sheet's continued points moved `d` along the unit normal there, its signed
/// distance is the sheet's less `d` (nothing at its own points, `t − d` at `t` along the normal),
/// its gradient the normal, and its partials by Weingarten's equations are its points' rates.
#[test]
fn a_sheets_offset_stands_its_distance_off_along_its_normal() {
    let net = dome();
    let sheet = Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(net.clone()));
    assert!(!sheet.has_offset() && sheet.has_parallel());
    let d = -1.;
    let offset = sheet.parallel(d,1e-9).and_then(|o| o.surface()).unwrap();
    assert_eq!(offset.kind(),"offset");
    // an offset's offset is the sheet's, by the sum
    let twice = offset.parallel(-0.5,1e-9).and_then(|o| o.surface()).unwrap();
    // inside the domain and past each of its edges, as far as a ball rolls on past a face
    for (u,v) in [(0.5,0.5),(0.1,0.9),(0.9,0.2),(-0.04,0.3),(1.03,0.7),(0.4,-0.05),(0.6,1.04)] {
        let [x,xu,xv,..] = net.d2_continued(u,v);
        let n = unit(cross(xu,xv));
        let p = offset.point([u,v]);
        assert!(norm(sub(p,add(x,scale(n,d)))) <= 1e-12,"({u}, {v}): the offset's point off the normal");
        assert!(offset.implicit(p).abs() <= 1e-10,"({u}, {v}): the offset's own point {:e} off it",offset.implicit(p));
        assert!(norm(sub(offset.gradient(p),n)) <= 1e-9,"({u}, {v}): the gradient is not the normal");
        for t in [-0.3,0.2] {
            let q = add(x,scale(n,t));
            assert!((offset.implicit(q)-(t-d)).abs() <= 1e-10,"({u}, {v}) at {t}: {}",offset.implicit(q));
            assert!((twice.implicit(q)-(t-d+0.5)).abs() <= 1e-10,"({u}, {v}) at {t}: the offset's offset");
        }
        // its partials, against its points' central differences
        let (_,su,sv) = offset.d1([u,v]);
        let h = 1e-5;
        let fd = |du: f64,dv: f64| scale(sub(offset.point([u+du,v+dv]),offset.point([u-du,v-dv])),0.5/h);
        for (got,want) in [(su,fd(h,0.)),(sv,fd(0.,h))] {
            assert!(norm(sub(got,want)) <= 1e-6*norm(want),"({u}, {v}): {got:?} against {want:?}");
        }
        // a point's foot on the offset is its foot on the continued sheet
        let uv = offset.inverse(p);
        assert!((uv[0]-u).abs() <= 1e-9 && (uv[1]-v).abs() <= 1e-9,"({u}, {v}): its foot read at {uv:?}");
    }
    // a surface of revolution is read too: its offset is itself one, its generatrix the
    // profile's parallel in the meridian plane, standing its distance off along the normal
    let turned = Surface::Revolution(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),
        Arc::new(Curve::BSpline(Arc::new(BSpline::new(2,clamped(2),vec![[1.,0.,0.],[2.,0.,1.],[1.,0.,2.]]).unwrap()))));
    assert!(turned.has_parallel());
    let moved = turned.parallel(0.1,1e-9).and_then(|o| o.surface()).unwrap();
    assert_eq!(moved.kind(),"revolution");
    for uv in [[0.,0.5],[1.,0.5],[2.,0.25],[4.,0.75]] {
        let n = turned.normal(uv).unwrap();
        let want = add(turned.point(uv),scale(n,0.1));
        assert!(norm(sub(moved.point(uv),want)) <= 1e-9,"{uv:?}: the turned offset off the normal");
    }
}

/// **A sheet carried on by its own polynomials is the same sheet**: `Net::extended`'s points past
/// the old domain are the continuation `Net::d2_continued` reads, and `ssi::same` takes a net and
/// itself carried on for one surface (as a round's strip run on past a face's edge lies on the
/// face's sheet), but not a net with a pole moved.
#[test]
fn a_sheet_carried_on_is_the_same_sheet() {
    use cad_kernel::ssi::same;
    let net = dome();
    let longer = net.extended(1,false,0.1).unwrap().extended(0,true,0.2).unwrap();
    assert_eq!(longer.domain(),[[0.,1.2],[-0.1,1.]]);
    for (u,v) in [(1.1,-0.05),(1.19,0.5),(0.3,-0.09),(0.5,0.5)] {
        let want = net.d2_continued(u,v)[0];
        assert!(norm(sub(longer.point(u,v),want)) <= 1e-11,"({u}, {v}): {:?} against {want:?}",longer.point(u,v));
    }
    let on = |n: Net| Surface::BSpline(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),Arc::new(n));
    assert!(same(&on(net.clone()),&on(longer.clone()),1e-9) && same(&on(longer.clone()),&on(net.clone()),1e-9));
    assert!(same(&on(net.clone()),&on(net.clone()),1e-9));
    let mut moved = net.clone();
    moved.poles[1][2][2] += 1e-3;
    assert!(!same(&on(net.clone()),&on(moved.clone()),1e-9));
    assert!(!same(&on(longer),&on(moved),1e-9));
}

/// **A crossing is read wherever in space the two curves are** (`query::enclosed_crossings`): the
/// parabola and the cubic of `splines_lying_in_a_face_cross_where_they_cross`, carried whole to each
/// of 120 places up to a hundred of their widths off, cross once in each, where they did, carried.
/// Newton's step was held to a part in 1e15 of the parameter, finer than the points' own rounding
/// moves it a few widths from the origin, and a crossing that never came to rest was left out: two
/// rounds' contacts on a boat's wall, 71° apart, whose crossing decides which vertex both have.
#[test]
fn splines_cross_wherever_they_are_carried() {
    use cad_kernel::query::enclosed_crossings;
    let (mut lo,mut hi) = (0.,1.);
    for _ in 0..200 { let m = 0.5*(lo+hi); if m*m+m*m*m < 1. { lo = m } else { hi = m } }
    let x = 0.5*(lo+hi);
    let a = 1.5;
    let mut missed = Vec::new();
    for k in 0..120 {
        let far = 0.9*k as f64;
        let by = [far*0.7,-far*0.5,far*0.3];
        let at = |poles: Vec<V>| poles.into_iter().map(|p| add(p,by)).collect::<Vec<V>>();
        let parabola = Curve::BSpline(Arc::new(BSpline::new(2,clamped(2),at(vec![[-1.,1.,2.],[0.5,-2.,2.],[2.,4.,2.]])).unwrap()));
        let cubic = Curve::BSpline(Arc::new(BSpline::new(3,clamped(3),
            at(vec![[0.,1.,2.],[a/3.,1.,2.],[2.*a/3.,1.,2.],[a,1.-a*a*a,2.]])).unwrap()));
        for (p,q) in [(&parabola,&cubic),(&cubic,&parabola)] {
            let found = enclosed_crossings(p,[0.,1.],q,[0.,1.],1e-9).expect("the crossing is read");
            let want = add([x,x*x,2.],by);
            if found.len() != 1 || norm(sub(found[0].1,want)) > 1e-12 { missed.push((k,found)) }
        }
    }
    assert!(missed.is_empty(),"{} of 240 missed: {missed:?}",missed.len());
}

/// **Two splines lying in a face cross where they cross** (`query::enclosed_crossings`, what the
/// Boolean reads where `crossings_in` has no closed form): neither a line nor a conic, their crossing
/// found by their enclosures and settled by Gauss–Newton — a parabola `y = x²` and a cubic
/// `y = 1 − x³` in the plane z = 2, which cross where `x² + x³ = 1` — and none read where one runs
/// along the other.
#[test]
fn splines_lying_in_a_face_cross_where_they_cross() {
    use cad_kernel::query::{crossings_in,enclosed_crossings};
    let plane = Surface::Plane(Frame::new([0.,0.,2.],[0.,0.,1.],[1.,0.,0.]));
    // y = x² over x in [−1, 2] as a quadratic Bézier; y = 1 − x³ over x in [0, 1.5] as a cubic one
    let parabola = Curve::BSpline(Arc::new(BSpline::new(2,clamped(2),vec![[-1.,1.,2.],[0.5,-2.,2.],[2.,4.,2.]]).unwrap()));
    let a = 1.5;
    let cubic = Curve::BSpline(Arc::new(BSpline::new(3,clamped(3),
        vec![[0.,1.,2.],[a/3.,1.,2.],[2.*a/3.,1.,2.],[a,1.-a*a*a,2.]]).unwrap()));
    // the root of x² + x³ = 1 in (0, 1), by bisection
    let (mut lo,mut hi) = (0.,1.);
    for _ in 0..200 { let m = 0.5*(lo+hi); if m*m+m*m*m < 1. { lo = m } else { hi = m } }
    let x = 0.5*(lo+hi);
    assert_eq!(crossings_in(&plane,&parabola,[0.,1.],&cubic,[0.,1.],1e-9).unwrap(),None);
    for (p,q) in [(&parabola,&cubic),(&cubic,&parabola)] {
        let found = enclosed_crossings(p,[0.,1.],q,[0.,1.],1e-9).expect("the crossing is read");
        assert_eq!(found.len(),1,"{found:?}");
        let (t,at) = found[0];
        assert!(norm(sub(at,[x,x*x,2.])) <= 1e-9,"{at:?} against x = {x}");
        assert!(norm(sub(p.point(t),at)) <= 1e-9);
    }
    // apart, they do not cross
    let high = Curve::BSpline(Arc::new(BSpline::new(3,clamped(3),
        vec![[0.,9.,2.],[a/3.,9.,2.],[2.*a/3.,9.,2.],[a,9.5,2.]]).unwrap()));
    assert_eq!(enclosed_crossings(&parabola,[0.,1.],&high,[0.,1.],1e-9),Some(vec![]));
    // along one another, the same parabola over a part of its stretch: nothing read
    assert_eq!(enclosed_crossings(&parabola,[0.,1.],&parabola,[0.2,0.7],1e-9),None);
}

/// The volume the round takes off the block, integrated from the patch alone: the patch is the
/// height field `z = h(x, y)`, the bicubic Bernstein sum (past the caps its tangent extension, as
/// the ball rolls on it there, `Net::run_on`); the ball's centre stands 1 under it along its normal, `C = F − N(F)` from its
/// foot `F`, and 1 off the side y = 0, so on the plane y = 1; in the plane x = c the round's
/// section is bounded by the side, the dome and the ball's arc from its touch on the side to its
/// touch on the dome, each point of the arc `C + slerp(e_side, N, s)` at the ball's centre whose arc
/// crosses x = c there. Its area by Green's theorem, Gauss–Legendre along each piece, and the
/// volume by Gauss–Legendre along x.
fn removed_by_sections() -> f64 {
    let bern = |t: f64| [(1.-t).powi(3),3.*t*(1.-t).powi(2),3.*t*t*(1.-t),t.powi(3)];
    let dbern = |t: f64| [-3.*(1.-t).powi(2),3.*(1.-t).powi(2)-6.*t*(1.-t),6.*t*(1.-t)-3.*t*t,3.*t*t];
    let sum = |bu: [f64;4],bv: [f64;4]| (0..4).map(|i| (0..4).map(|j| bu[i]*bv[j]*HEIGHTS[i][j]).sum::<f64>()).sum::<f64>();
    // (past the caps, `d` beyond the square's edge at `e`, its tangent extension: the edge's height
    // and its rates there carried on along x)
    let past = |x: f64| { let e = x.clamp(0.,SIDE); (e/SIDE,x-e) };
    let h = |x: f64,y: f64| { let (e,d) = past(x); sum(bern(e),bern(y/SIDE))+d*sum(dbern(e),bern(y/SIDE))/SIDE };
    let hx = |x: f64,y: f64| sum(dbern(past(x).0),bern(y/SIDE))/SIDE;
    let hy = |x: f64,y: f64| { let (e,d) = past(x); (sum(bern(e),dbern(y/SIDE))+d*sum(dbern(e),dbern(y/SIDE))/SIDE)/SIDE };
    let normal = |x: f64,y: f64| unit([-hx(x,y),-hy(x,y),1.]);
    let centre = |x: f64,y: f64| sub([x,y,h(x,y)],normal(x,y));
    // the foot's y whose centre stands on y = 1, by the secant method
    let foot_y = |x: f64| secant(|y| centre(x,y)[1]-1.,0.2,0.4);
    let arc = |xf: f64,s: f64| {
        let yf = foot_y(xf);
        let (c,es,ed) = (centre(xf,yf),[0.,-1.,0.],normal(xf,yf));
        let phi = dot(es,ed).clamp(-1.,1.).acos();
        add(c,scale(add(scale(es,((1.-s)*phi).sin()),scale(ed,(s*phi).sin())),1./phi.sin()))
    };
    // the foot's x whose arc crosses x = c at `s`
    let foot_x = |c: f64,s: f64,start: f64| secant(|x| arc(x,s)[0]-c,start,start+0.01);
    // Gauss–Legendre over [a, b] in `panels` panels of eight points
    let rule = gauss_legendre(8);
    let gauss = |a: f64,b: f64,panels: usize,f: &mut dyn FnMut(f64) -> f64| -> f64 {
        let w = (b-a)/panels as f64;
        (0..panels).map(|k| { let m = a+w*(k as f64+0.5);
            rule.iter().map(|&(t,g)| 0.5*w*g*f(m+0.5*w*t)).sum::<f64>() }).sum()
    };
    // (where the foot runs off the square, at a cap, the dome's extension turns its curvature off:
    // each integral is split there, so each piece Gauss–Legendre reads is smooth)
    let bisect = |f: &dyn Fn(f64) -> f64,mut a: f64,mut b: f64| {
        let fa = f(a);
        for _ in 0..80 { let m = 0.5*(a+b); if (f(m) > 0.) == (fa > 0.) { a = m } else { b = m } }
        0.5*(a+b)
    };
    let pieces = |a: f64,b: f64,cuts: &mut Vec<f64>| -> Vec<f64> {
        cuts.retain(|&x| x > a && x < b);
        cuts.sort_by(f64::total_cmp);
        [vec![a],cuts.clone(),vec![b]].concat()
    };
    let area = |c: f64| {
        // the arc, from the side's touch to the dome's: ½ (y z' − z y') along s, x held at c, split
        // where its foot crosses a cap
        let mut cuts: Vec<f64> = [0.,SIDE].iter().filter_map(|&cap| {
            let g = |s: f64| foot_x(c,s,c)-cap;
            (g(0.)*g(1.) < 0.).then(|| bisect(&g,0.,1.))
        }).collect();
        let ends = pieces(0.,1.,&mut cuts);
        let along: f64 = ends.windows(2).map(|w| {
            let mut start = c;
            gauss(w[0],w[1],4,&mut |s| {
                let x = foot_x(c,s,start);
                start = x;
                let e = 1e-6;
                let p = arc(x,s);
                let ps = scale(sub(arc(x,s+e),arc(x,s-e)),0.5/e);
                let px = scale(sub(arc(x+e,s),arc(x-e,s)),0.5/e);
                let dp = add(ps,scale(px,-ps[0]/px[0]));
                0.5*(p[1]*dp[2]-p[2]*dp[1])
            })
        }).sum();
        // the dome, from its touch back to the corner over the side: z = h(c, y), y from its touch to 0
        let ya = arc(foot_x(c,1.,c),1.)[1];
        let over = gauss(0.,ya,4,&mut |y| 0.5*(y*hy(c,y)-h(c,y)));
        // (the side, y = 0, adds nothing)
        (along-over).abs()
    };
    // along x, split where the arc's ends have their feet at a cap
    let mut cuts: Vec<f64> = [0.,SIDE].iter().flat_map(|&cap| [0.,1.].map(|s| arc(cap,s)[0])).collect();
    let ends = pieces(0.,SIDE,&mut cuts);
    ends.windows(2).map(|w| gauss(w[0],w[1],(40.*(w[1]-w[0])/SIDE).ceil() as usize,&mut |c| area(c))).sum()
}

/// **The Bézier dome block with one top edge rounded** (brep-bench's fillet/bezier-dome-one-edge):
/// both faces at the edge are sheets — the bicubic dome and the side y = 0, a net flat in its
/// plane — and the ball rolls on past the caps x = 0 and x = 20 on the sheets run on along their
/// tangents, the
/// round cut off by the caps. Valid, and its volume the block's less what the sections say the
/// round takes (`removed_by_sections`); the block's own volume is the mean of the patch's heights
/// over the square, each Bernstein polynomial's integral a quarter.
#[test]
fn the_bezier_dome_block_rounded_along_one_top_edge() {
    let block = domed_block();
    let mean: f64 = HEIGHTS.iter().flatten().sum::<f64>()/16.;
    assert!((volume(&block)-mean*SIDE*SIDE).abs() <= 1e-9*mean*SIDE*SIDE,"{}",volume(&block));
    // the edge picked over x = 10, where the dome's edge stands at the Bernstein mean of its heights
    let round = roll(&block,[SIDE/2.,0.,5.],1.,tolerance(block.size())).unwrap();
    assert!(!round.concave);
    let rounded = combined(&block,&round.piece,Op::Cut,0.).unwrap();
    rounded.check(tolerance(rounded.size())).unwrap();
    assert_eq!(rounded.faces().len(),7);
    let want = mean*SIDE*SIDE-removed_by_sections();
    let got = volume(&rounded);
    assert!((got-want).abs() <= 1e-7,"the rounded block's volume {got} against {want} ({:e})",got-want);
}

/// **The dome's round is an arc across, exactly, and fitted along only where it misses**
/// (`fillet::canal_fitted`): its canal is one rational quadratic span across — three poles, the
/// ball's arc between its contacts — so every section of it is a circle of the ball's radius to the
/// fit (exactly at its sites), read here through three of its points and holding four between;
/// along the run its sites are halved only where the net misses the canal by a tenth of the
/// boundary's tolerance: 143 × 3 poles. A net of cubics both ways, every stretch doubled alike, was
/// 257 × 65.
#[test]
fn the_bezier_domes_round_is_its_balls_arc_across() {
    let block = domed_block();
    let tol = tolerance(block.size());
    let round = roll(&block,[SIDE/2.,0.,5.],1.,tol).unwrap();
    let canal: Vec<&Net> = round.piece.faces().iter().filter_map(|f| match &f.surface {
        Surface::BSpline(_,n) if n.weights.is_some() => Some(&**n),
        _ => None,
    }).collect();
    let [net] = canal[..] else { panic!("{} rational faces in the round's piece",canal.len()) };
    assert_eq!((net.dv,net.poles[0].len()),(2,3),"the canal across: degree {} over {} poles",net.dv,net.poles[0].len());
    assert!(net.poles.len() <= 160,"the canal along: {} poles",net.poles.len());
    // (each section the circle through its ends and middle, its radius the ball's)
    let circle = |a: V,b: V,c: V| -> (V,f64) {
        let (u,v) = (sub(b,a),sub(c,a));
        let n = cross(u,v);
        let o = add(a,scale(add(scale(cross(v,n),dot(u,u)),scale(cross(n,u),dot(v,v))),0.5/dot(n,n)));
        (o,norm(sub(a,o)))
    };
    let [[u0,u1],_] = net.domain();
    for i in 0..=64 {
        let u = u0+(u1-u0)*i as f64/64.;
        let p = |v: f64| net.point(u,v);
        let (o,r) = circle(p(0.),p(0.5),p(1.));
        assert!((r-1.).abs() <= 10.*tol,"the section at {u}: a circle of radius {r}");
        for v in [0.1,0.25,0.75,0.9] {
            let off = norm(sub(p(v),o))-r;
            assert!(off.abs() <= 10.*tol,"the section at {u}: its point at {v} {off:e} off its circle");
        }
    }
}

/// **A rim rounded on a side of faces cut from one sheet** (brep-bench's fillet/nurbs-cylinder-rim):
/// a cylinder's side as the rational quadratic circle carried up, cut in two faces at its middle
/// (`build::grid_sheet`, each face on its own half of the net), its top rim rounded 1. The ball
/// reads the two as one side, rolling on the offset of their nets joined (`Net::joined_u`), and the
/// run round the rim closes: the solid is the analytic cylinder's rounded, `πR²h − 2π(R − d)(1 −
/// π/4)r²` by Pappus, its area `150π − 19π + 2π(4 + 2/π)π/2`, to the fit's bar. Two halves of one
/// net joined are the net.
#[test]
fn a_rim_on_a_side_cut_from_one_sheet_rolls_round_it() {
    use cad_kernel::build::{disc,face,grid_sheet};
    use cad_kernel::sew::sewn;
    use std::f64::consts::{FRAC_1_SQRT_2,PI};
    let (big,h,r) = (5.,10.,1.);
    let circle = [[1.,0.],[1.,1.],[0.,1.],[-1.,1.],[-1.,0.],[-1.,-1.],[0.,-1.],[1.,-1.],[1.,0.]];
    let w = |i: usize| if i % 2 == 1 { FRAC_1_SQRT_2 } else { 1. };
    let net = Net::of(2,1,vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.],vec![0.,0.,1.,1.],circle.iter().map(|&[x,y]| vec![[big*x,big*y,0.],[big*x,big*y,h]]).collect(),Some((0..9).map(|i| vec![w(i),w(i)]).collect()));
    // the halves joined are the whole, point for point
    let halves = [net.segment([0.,0.5],[0.,1.]),net.segment([0.5,1.],[0.,1.])];
    let whole = halves[0].joined_u(&halves[1],1e-12).unwrap();
    for k in 0..=16 {
        let u = k as f64/16.;
        let (p,q) = (whole.point(u,0.3),net.point(u,0.3));
        assert!(norm(sub(p,q)) <= 1e-12,"the joined net at {u}: {p:?} against {q:?}");
    }
    assert!(halves[1].joined_u(&halves[1],1e-12).is_none());
    let side = grid_sheet(&net,&[0.,0.5,1.],&[0.,1.],&["east".into(),"west".into()],[true,false]).unwrap();
    let ends = [face(&disc([0.;3],[0.,0.,-1.],big)).unwrap(),face(&disc([0.,0.,h],[0.,0.,1.],big)).unwrap()];
    let cylinder = sewn(&[side,ends[0].clone(),ends[1].clone()],tolerance(2.*h)).unwrap();
    // (a run along the one half's rim goes on past it, round the other's too)
    let named = |n: &str| cylinder.faces().iter().position(|f| f.name == n).unwrap();
    let (east,west) = (named("east"),named("west"));
    let of = |f: usize| cylinder.faces()[f].loops.iter().flatten().map(|c| c.edge).collect::<Vec<_>>();
    let top = (0..cylinder.faces().len()).filter(|&f| f != east && f != west).find(|&f| of(f).iter().all(|&e|
        cylinder.edges()[e.index()].v.iter().all(|v| cylinder.vertices()[v.index()].p[2] > h/2.))).unwrap();
    let rim = |f: usize| of(f).into_iter().filter(|e| of(top).contains(e)).map(|e| e.index()).collect::<Vec<_>>();
    let tol = tolerance(cylinder.size());
    assert_eq!(cad_kernel::fillet::sheet_run(&cylinder,&rim(east),[&[east],&[top]],tol),Some(Vec::new()),"round a loop, it ends nowhere");
    assert_eq!(cad_kernel::fillet::sheet_run(&cylinder,&[rim(east),rim(west)].concat(),[&[east,west],&[top]],tol),None);
    let round = roll(&cylinder,[0.,big,h],r,tolerance(cylinder.size())).unwrap();
    assert!(!round.concave);
    let out = combined(&cylinder,&round.piece,Op::Cut,0.).unwrap();
    out.check(1e-7).unwrap();
    let d = r*(10.-3.*PI)/(12.-3.*PI);
    let want = PI*big*big*h-2.*PI*(big-d)*(1.-PI/4.)*r*r;
    assert!((volume(&out)-want).abs() <= 1e-9*want,"the volume: {} against {want}",volume(&out));
    let area: f64 = out.faces().iter().map(|f| cad_kernel::props::area(&out,f)).sum();
    let want = 150.*PI-19.*PI+2.*PI*(4.+2./PI)*PI/2.;
    assert!((area-want).abs() <= 1e-9*want,"the area: {area} against {want}");
}

/// **A side cut from one gently curved sheet is one side from whichever of its faces it is asked**: a
/// block's top arched by 14° in all, cut in two along the arch, so the later face ends within 14° of the
/// way the earlier one sets out, though it is the earlier that comes first. The run along either half's
/// rim goes on past it to the block's walls.
#[test]
fn a_gently_curved_side_cut_in_two_is_one_side_from_either_face() {
    let wall = |a: [f64;2],b: [f64;2]| Net::of(1,1,vec![0.,0.,1.,1.],vec![0.,0.,1.,1.],
        [a,b].iter().map(|&[x,y]| vec![[x,y,0.],[x,y,3.]]).collect(),None);
    let arch = Net::of(2,1,clamped(2),clamped(1),[[10.,4.],[5.,4.6],[0.,4.]].iter().map(|&[x,y]| vec![[x,y,0.],[x,y,3.]]).collect(),None);
    let halves = [[0.,0.5],[0.5,1.]].map(|u| arch.segment(u,[0.,1.]));
    let b = lofted([0.;3],[0.,0.,1.],[0.,3.],vec![vec![wall([0.,0.],[10.,0.]),wall([10.,0.],[10.,4.]),
        halves[0].clone(),halves[1].clone(),wall([0.,4.],[0.,0.])]]).unwrap();
    let tol = tolerance(b.size());
    let cap = b.faces().iter().position(|f| matches!(&f.surface,Surface::Plane(_)) && f.outward([5.,2.,3.]).is_some_and(|n| n[2] > 0.5)).unwrap();
    let edges = |f: usize| b.faces()[f].loops.iter().flatten().map(|c| c.edge.index()).collect::<Vec<_>>();
    for half in &halves {
        let side = b.faces().iter().position(|f| matches!(&f.surface,Surface::BSpline(_,n) if n.poles == half.poles)).unwrap();
        let rim: Vec<usize> = edges(side).into_iter().filter(|e| edges(cap).contains(e)).collect();
        let stops = cad_kernel::fillet::sheet_run(&b,&rim,[&[side],&[cap]],tol).expect("the run goes on past the half asked");
        assert_eq!(stops.len(),2,"it ends at the block's two walls");
    }
}

/// A shallow crease between two authored sheets stays a boundary of each rim run.
#[test]
fn a_rim_run_stops_at_a_shallow_crease() {
    let wall = |xy: &[[f64;2]]| Net::of(xy.len()-1,1,clamped(xy.len()-1),clamped(1),
        xy.iter().map(|&[x,y]| vec![[x,y,0.],[x,y,3.]]).collect(),None);
    // The transverse derivatives turn by about 14° at the shared row.
    let halves = [wall(&[[10.,4.],[7.5,4.2],[5.,4.5]]),wall(&[[5.,4.5],[2.5,4.2],[0.,4.]])];
    let b = lofted([0.;3],[0.,0.,1.],[0.,3.],vec![vec![wall(&[[0.,0.],[10.,0.]]),
        wall(&[[10.,0.],[10.,4.]]),halves[0].clone(),halves[1].clone(),wall(&[[0.,4.],[0.,0.]])]]).unwrap();
    let tol = tolerance(b.size());
    let cap = b.faces().iter().position(|f| matches!(&f.surface,Surface::Plane(_)) && f.outward([5.,2.,3.]).is_some_and(|n| n[2] > 0.5)).unwrap();
    let edges = |f: usize| b.faces()[f].loops.iter().flatten().map(|c| c.edge.index()).collect::<Vec<_>>();
    let cap_edges = edges(cap);
    for half in &halves {
        let side = b.faces().iter().position(|f| matches!(&f.surface,Surface::BSpline(_,n) if n.poles == half.poles)).unwrap();
        let rim: Vec<usize> = edges(side).into_iter().filter(|e| cap_edges.contains(e)).collect();
        assert_eq!(rim.len(),1);
        assert_eq!(cad_kernel::fillet::sheet_run(&b,&rim,[&[side],&[cap]],tol),None);
    }
}

/// **Two nets whose `v` knots differ by rounding are one sheet's** (#904): faces cut from one swept
/// sheet are fitted each on its own, their ends apart by a part in 10¹². Joined where that moves the
/// surface by less than the joint's tolerance, the joined net each half's own to it; refused where it
/// moves it by more.
#[test]
fn nets_whose_knots_differ_by_less_than_the_joint_reads_are_joined() {
    let pole = |i: usize,j: usize| [i as f64,j as f64,0.1*((i*i) as f64)-0.2*((j*j) as f64)];
    let half = |from: usize,end: f64| Net::of(3,3,vec![0.,0.,0.,0.,1.,1.,1.,1.],vec![-end,-end,-end,-end,end,end,end,end],
        (from..from+4).map(|i| (0..4).map(|j| pole(i,j)).collect()).collect(),None);
    let first = half(0,2.04);
    for (off,joins) in [(0.,true),(4e-12,true),(1e-9,true),(1e-5,false)] {
        let next = half(3,2.04+off);
        let Some(net) = first.joined_u(&next,1e-8) else { assert!(!joins,"knots {off:e} apart are joined"); continue };
        assert!(joins,"knots {off:e} apart are not one sheet's to 1e-8");
        for k in 0..=8 {
            let (u,v) = (k as f64/8.,-2.+0.5*k as f64);
            for (p,q) in [(net.point(u,v),first.point(u,v)),(net.point(1.+u,v),next.point(u,v))] {
                assert!(norm(sub(p,q)) <= 1e-8,"at ({u}, {v}): {p:?} against {q:?}");
            }
        }
    }
}

/// **A flat along a sheet whose curvature jumps is fitted between the jumps** (#904): a block with a
/// wavy wall, cubics met end to end with their slopes alone alike (each knot twice), sheared along the
/// wall so the lines the curvature jumps along lean across the run, chamfered along its top.  Every
/// point of the flat stands at distances from the two faces that sum to the leg, and the net has a few
/// poles a span: fitted across the lines, it halves at each of them without end.
#[test]
fn a_flat_along_a_sheet_is_fitted_between_the_lines_its_curvature_jumps_along() {
    const LEG: f64 = 0.4;
    let (high,shear,crests) = (4.,1.5,[0.,1.,0.4,1.2,0.]);
    // the wall along `y`, its slope nothing at each crest (whose pole, midway between its neighbours, a
    // knot written twice leaves out)
    let wall: Vec<[f64;2]> = std::iter::once([10.,0.]).chain((0..4).flat_map(|i| {
        let y = 5.*i as f64;
        [[10.+crests[i],y+5./3.],[10.+crests[i+1],y+10./3.]]
    })).chain([[10.,20.]]).collect();
    let knots = {
        let inner = (1..4).flat_map(|i| [i as f64/4.;2]);
        std::iter::repeat_n(0.,4).chain(inner).chain(std::iter::repeat_n(1.,4)).collect::<Vec<_>>()
    };
    // (sections square to `z`, counter-clockwise about it, each net's `u` round and its `v` up)
    let at = |[x,y]: [f64;2],k: usize| [x,y+shear*k as f64,high*k as f64];
    let line = |p: [f64;2],q: [f64;2]| Net::of(1,1,clamped(1),clamped(1),[p,q].iter().map(|&p| vec![at(p,0),at(p,1)]).collect(),None);
    let nets = vec![
        line([0.,0.],[10.,0.]),
        Net::of(3,1,knots,clamped(1),wall.iter().map(|&p| vec![at(p,0),at(p,1)]).collect(),None),
        line([10.,20.],[0.,20.]),
        line([0.,20.],[0.,0.]),
    ];
    let block = lofted([0.;3],[0.,0.,1.],[0.,high],vec![nets]).unwrap();
    let tol = tolerance(block.size());
    let sheet = block.faces().iter().map(|f| &f.surface).find(|s| matches!(s,Surface::BSpline(_,n) if n.du == 3)).unwrap().clone();
    let piece = cad_kernel::fillet::flat_along(&block,[11.,5.+shear,high],[LEG;2],None,tol).unwrap();
    let nets: Vec<&Net> = piece.faces().iter().filter_map(|f| match &f.surface {
        Surface::BSpline(_,n) if n.du == 3 && n.dv == 3 => Some(&**n),_ => None }).collect();
    let [flat] = nets[..] else { panic!("one fitted face, not {}",nets.len()) };
    let Surface::BSpline(_,wall) = &sheet else { unreachable!() };
    let ([u0,u1],[v0,v1]) = (flat.domain()[0],flat.domain()[1]);
    // (within the run, off its ends' own sections)
    for i in 8..=56 {
        for j in 0..=6 {
            let p = flat.point(u0+(u1-u0)*i as f64/64.,v0+(v1-v0)*j as f64/6.);
            // (the wall's own polynomials carried on, where the foot is past its top edge)
            let [mut u,mut v] = sheet.inverse(p);
            for _ in 0..60 {
                let [x,xu,xv,..] = wall.d2_continued(u,v);
                let (off,a,b,c) = (sub(p,x),dot(xu,xu),dot(xu,xv),dot(xv,xv));
                let (f,g,det) = (dot(off,xu),dot(off,xv),a*c-b*b);
                (u,v) = (u+(c*f-b*g)/det,v+(a*g-b*f)/det);
            }
            let sum = norm(sub(wall.d2_continued(u,v)[0],p))+(p[2]-high).abs();
            assert!((sum-LEG).abs() <= 10.*tol,"at {p:?} the distances sum to {sum}, not {LEG}");
        }
    }
    let (nu,nv) = (flat.poles.len(),flat.poles[0].len());
    assert!(nu <= 250 && nv <= 20,"{nu} by {nv} poles along four spans");
    let out = combined(&block,&piece,Op::Cut,0.).unwrap();
    out.check(1e-6).unwrap();
}

/// The poles of a cubic profile 10 tall that swells and necks, off the axis `z`.
const VASE: [[f64;3];4] = [[4.,0.,0.],[6.,0.,3.],[3.,0.,7.],[4.,0.,10.]];

/// The solid of the profile `edges` in the half-plane `y = 0`, `x ≥ 0`, turned `by` about `z`.
fn turned(edges: Vec<ProfileEdge>,by: f64) -> Brep {
    revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![edges]},[0.;3],[0.,0.,1.],by).unwrap()
}

/// The straight edges of a profile through the points `[x, z]`.
fn straight(through: &[[f64;2]]) -> Vec<ProfileEdge> {
    through.windows(2).map(|w| ProfileEdge::Line {a:[w[0][0],0.,w[0][1]],b:[w[1][0],0.,w[1][1]]}).collect()
}

/// The solid between the spline `c`, a profile rising in the half-plane `y = 0`, and the axis,
/// turned `by`.
fn turned_under(c: &BSpline,by: f64) -> Brep {
    let [lo,hi] = c.domain();
    let (a,z) = (c.point(lo),c.point(hi));
    let mut edges = vec![ProfileEdge::Spline(Arc::new(c.clone()))];
    edges.extend(straight(&[[z[0],z[2]],[0.,z[2]],[0.,a[2]],[a[0],a[2]]]));
    turned(edges,by)
}

/// `b` with `piece` taken off it or put on, sound, by `piece`'s volume.
fn worked(b: &Brep,piece: &Brep,op: Op) {
    let out = combined(b,piece,op,0.).unwrap();
    out.check(1e-6).unwrap();
    let by = if op == Op::Cut { -volume(piece) } else { volume(piece) };
    assert!((volume(&out)-volume(b)-by).abs() <= 1e-6,"{} from {} by {by}",volume(&out),volume(b));
}

/// **A ball wider than a turned bore is refused**: the floor of a bore of radius 2 at its foot, its
/// wall a spline turned, rounded by a ball of radius 1.5, and refused one of 3, which touches the wall
/// from past the axis alone. Rolled there, its piece's volume was less than nothing.
#[test]
fn a_ball_wider_than_a_turned_bore_is_refused() {
    let wall = BSpline::new(3,clamped(3),vec![[3.,0.,10.],[2.5,0.,6.],[2.2,0.,4.],[2.,0.,2.]]).unwrap();
    let mut edges = straight(&[[2.,2.],[0.,2.],[0.,0.],[10.,0.],[10.,10.],[3.,10.]]);
    edges.push(ProfileEdge::Spline(Arc::new(wall)));
    let cup = turned(edges,std::f64::consts::TAU);
    let tol = tolerance(cup.size());
    let floor = roll(&cup,[2.,0.,2.],1.5,tol).unwrap();
    assert!(floor.concave && volume(&floor.piece) > 0.);
    worked(&cup,&floor.piece,Op::Union);
    let why = roll(&cup,[2.,0.,2.],3.,tol).unwrap_err().to_string();
    assert!(why.contains("is larger than"),"{why}");
}

/// **A flat along a turned spline is fitted between its profile's knots**: a body turned from two
/// cubics met with their slopes alone alike, cut by a plane along its axis and chamfered along the cut.
/// Every point of the flat whose foot is on the turned face stands at distances from the two that sum
/// to the leg, and the net has a few hundred poles, where one fitted across the knot had thousands.
#[test]
fn a_flat_along_a_turned_spline_is_fitted_between_its_profiles_knots() {
    const LEG: f64 = 0.4;
    let poles = [[4.,0.],[5.2,1.5],[5.2,3.5],[4.6,5.],[3.4,8.],[4.,10.]].map(|[x,z]| [x,0.,z]);
    let c = BSpline::new(3,vec![0.,0.,0.,0.,0.5,0.5,1.,1.,1.,1.],poles.to_vec()).unwrap();
    let body = kept(&turned_under(&c,std::f64::consts::TAU),[2.5,0.,0.],[-1.,0.,0.],0.).unwrap();
    let tol = tolerance(body.size());
    let r = c.point(0.4);
    let piece = flat_along(&body,[2.5,(r[0]*r[0]-6.25).sqrt(),r[2]],[LEG;2],None,tol).unwrap();
    let nets: Vec<&Net> = piece.faces().iter().filter_map(|f| match &f.surface { Surface::BSpline(_,n) => Some(&**n),_ => None }).collect();
    let [flat] = nets[..] else { panic!("one fitted face, not {}",nets.len()) };
    assert!(flat.poles.len() <= 400,"{} poles along two spans",flat.poles.len());
    let wall = body.faces().iter().map(|f| &f.surface).find(|s| s.kind() == "revolution").unwrap();
    let ([u0,u1],[v0,v1]) = (flat.domain()[0],flat.domain()[1]);
    let mut read = 0;
    for i in 0..=64 {
        for j in 0..=6 {
            let p = flat.point(u0+(u1-u0)*i as f64/64.,v0+(v1-v0)*j as f64/6.);
            let foot = wall.inverse(p);
            if !(foot[1] > 1e-6 && foot[1] < 1.-1e-6) { continue }
            read += 1;
            let sum = norm(sub(wall.point(foot),p))+(2.5-p[0]).abs();
            assert!((sum-LEG).abs() <= 10.*tol,"at {p:?} the distances sum to {sum}, not {LEG}");
        }
    }
    assert!(read > 300,"{read} points of the flat read");
    worked(&body,&piece,Op::Cut);
}

/// **A turned spline's profile is run on whatever weights it is written with**: the edge up a sector of a
/// turned cubic, its top cut off aslant so the ball rolls on past the profile's end, rounded to one
/// volume where the profile is polynomial and where it is that cubic written with weights rising
/// `1.3` fold, its parameter another.
#[test]
fn a_rational_turned_profile_is_run_on_as_its_polynomial_is() {
    let poles = VASE.to_vec();
    let weights = (0..4).map(|i| 1.3f64.powi(i)).collect();
    let rounded = |c: BSpline| {
        let sector = kept(&turned_under(&c,2.),[4.,0.,9.9],[0.,0.5f64.sin(),-0.5f64.cos()],0.).unwrap();
        let x = roll(&sector,c.point(0.5),0.3,tolerance(sector.size())).unwrap();
        worked(&sector,&x.piece,Op::Cut);
        volume(&x.piece)
    };
    let (plain,rational) = (rounded(BSpline::of(3,clamped(3),poles.clone(),None,false)),rounded(BSpline::of(3,clamped(3),poles,Some(weights),false)));
    assert!((plain-rational).abs() <= 1e-7,"{plain} against {rational}");
}

/// A parallel to the quadratic meridian (4 + t², 0, 2t) is carried past both
/// ends. The roll uses tangent continuations and the flat extends the polynomial.
#[test]
fn a_parallel_turned_profile_is_run_on_at_both_ends() {
    let frame = Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]);
    let spline = BSpline::new(2,clamped(2),vec![[4.,0.,0.],[4.,0.,1.],[5.,0.,2.]]).unwrap();
    let base = Surface::Revolution(frame,Arc::new(Curve::BSpline(Arc::new(spline))));
    let offset = 0.15;
    let Surface::Revolution(_,profile) = base.normal_moved(offset).unwrap() else {
        panic!("a surface of revolution stays one under a normal offset")
    };
    let (a,b) = (profile.point(0.),profile.point(1.));
    let mut edges = vec![ProfileEdge::Exact((*profile).clone())];
    edges.extend(straight(&[[b[0],b[2]],[0.,b[2]],[0.,a[2]],[a[0],a[2]]]));
    let keep = [0.,0.5f64.sin(),-0.5f64.cos()];
    let sector = kept(&turned(edges,2.),[b[0],0.,b[2]-0.02],keep,0.).unwrap();
    let at = profile.point(0.5);
    let tol = tolerance(sector.size());
    let round = roll(&sector,at,0.06,tol).unwrap().piece;
    let flat = flat_along(&sector,at,[0.06;2],None,tol).unwrap();

    for (piece,smooth) in [(&round,false),(&flat,true)] {
        piece.check(10.*tol).unwrap();
        let extended = piece.faces().iter().find_map(|f| match &f.surface {
            Surface::Revolution(_,c) => Some(c),
            _ => None,
        }).unwrap();
        let [lo,hi] = extended.exact_span().unwrap();
        assert!(lo < 0. && hi > 1.,"extended span: [{lo}, {hi}]");
        for t in [lo,lo/2.,0.,0.25,0.5,0.75,1.,(1.+hi)/2.,hi] {
            let station = if smooth { t } else { t.clamp(0.,1.) };
            let radius = 4.+station*station+2.*station*(t-station);
            let scale = offset/(1.+station*station).sqrt();
            let want = [radius+scale,0.,2.*t-scale*station];
            let got = extended.point(t);
            assert!(norm(sub(got,want)) <= tol,"smooth={smooth}, t={t}: {got:?} against {want:?}");
        }
    }
}

/// **A turned profile run on stops short of the axis**: the edge up a sector of a turned cubic whose
/// foot runs in toward the axis, its top cut off aslant, chamfered by legs that carry the flat past the
/// foot as far as the profile's own polynomials take to reach the axis, and by shorter ones.
#[test]
fn a_flat_past_a_turned_profiles_foot_keeps_clear_of_the_axis() {
    let c = BSpline::new(3,clamped(3),VASE.to_vec()).unwrap();
    let sector = kept(&turned_under(&c,2.),[4.,0.,9.9],[0.,0.5f64.sin(),-0.5f64.cos()],0.).unwrap();
    let tol = tolerance(sector.size());
    for leg in [0.3,0.8] {
        let piece = flat_along(&sector,c.point(0.5),[leg;2],None,tol).unwrap();
        for (i,uses) in piece.uses().iter().enumerate() {
            let e = &piece.edges()[i];
            for u in uses {
                let face = piece.face(u.face);
                let pcurve = &face.loops[u.lp][u.at].pcurve;
                for k in 0..=64 {
                    let t = e.t[0]+(e.t[1]-e.t[0])*k as f64/64.;
                    let p = e.point(t,piece.vertices());
                    let on = face.surface.point(pcurve.at(t,e,&face.surface,piece.vertices()));
                    let gap = norm(sub(p,on));
                    assert!(gap <= tol,
                        "edge {i} on face {} misses its pcurve by {gap:e} at {t}",u.face.index());
                }
            }
        }
        worked(&sector,&piece,Op::Cut);
    }
}

/// **A smooth crease cut off at both its ends on one turned face is rolled its whole length**: a turned
/// cubic cut to a plane going on tangent into a cylinder, the ball crossing their seam and rolled on past
/// both caps over the one turned face, its strip there run on past both ends of the profile.
#[test]
fn a_smooth_crease_on_one_turned_face_is_rolled_past_both_its_ends() {
    let c = BSpline::new(3,clamped(3),VASE.to_vec()).unwrap();
    // the plane `x = 2.5` up to `z = 5`, then an arc of radius 12 bending in from it
    const R: f64 = 12.;
    let (sin,cos) = 0.6f64.sin_cos();
    let end = [2.5-R+R*cos,5.+R*sin];
    let mut edges = straight(&[[-9.,-1.],[2.5,-1.],[2.5,5.]]);
    edges.push(ProfileEdge::Arc {frame:Frame::new([2.5-R,0.,5.],[0.,-1.,0.],[1.,0.,0.]),r:R,span:Some([0.,0.6])});
    edges.extend(straight(&[end,[-9.,end[1]],[-9.,-1.]]));
    let side = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![edges]},-10.,10.).unwrap();
    let body = combined(&turned_under(&c,std::f64::consts::TAU),&side,Op::Common,0.).unwrap();
    let p = c.point(0.45);
    for r in [0.2,0.5] {
        let x = roll(&body,[2.5,(p[0]*p[0]-6.25).sqrt(),p[2]],r,tolerance(body.size())).unwrap();
        assert_eq!(x.chain.len(),2,"the crease either side of the seam");
        worked(&body,&x.piece,Op::Cut);
    }
}

/// **A strip between two sides of the line a ring's section is joined to itself along is seamed the
/// short way**: a ring turned from a closed spline joined at its outer equator, and a torus, each kept
/// below a plane a little over it, their outer rims rounded and chamfered across that line.
#[test]
fn a_rim_beside_the_line_a_rings_section_closes_on_is_rounded_across_it() {
    let section = [[10.,0.],[10.,1.2],[8.,1.5],[6.,1.2],[6.,0.],[6.,-1.2],[8.,-1.5],[10.,-1.2],[10.,0.]].map(|[x,z]| [x,0.,z]);
    let closed = BSpline::new(3,vec![0.,0.,0.,0.,1.,2.,3.,4.,5.,6.,6.,6.,6.],section.to_vec()).unwrap();
    let circle = ProfileEdge::Arc {frame:Frame::new([8.,0.,0.],[0.,-1.,0.],[1.,0.,0.]),r:2.,span:None};
    for edge in [ProfileEdge::Spline(Arc::new(closed)),circle] {
        let ring = kept(&turned(vec![edge],std::f64::consts::TAU),[0.,0.,0.05],[0.,0.,-1.],0.).unwrap();
        let tol = tolerance(ring.size());
        worked(&ring,&roll(&ring,[10.,0.,0.05],0.2,tol).unwrap().piece,Op::Cut);
        worked(&ring,&flat_along(&ring,[10.,0.,0.05],[0.2;2],None,tol).unwrap(),Op::Cut);
    }
}

/// A leaning cap cuts across a fitted flat. The new edge must stay on both faces at the
/// sector's model tolerance, through the cut that assembles the chamfer (#1940).
#[test]
fn a_fitted_flat_meets_its_leaning_cap_to_model_tolerance() {
    let c = BSpline::new(3,clamped(3),VASE.to_vec()).unwrap();
    let o = [4.,0.,9.9];
    let keep = [0.,0.5f64.sin(),-0.5f64.cos()];
    let sector = kept(&turned_under(&c,2.),o,keep,0.).unwrap();
    let tol = tolerance(sector.size());
    let piece = flat_along(&sector,c.point(0.5),[0.8;2],None,tol).unwrap();
    let out = combined(&sector,&piece,Op::Cut,0.).unwrap();
    for (name,shape) in [("piece",&piece),("chamfer",&out)] {
        shape.check(tol).unwrap_or_else(|e| panic!("{name}: {e}"));
        let mut found = false;
        for (i,uses) in shape.uses().iter().enumerate() {
            let on_flat = uses.iter().any(|u| matches!(shape.face(u.face).surface,Surface::BSpline(..)));
            let on_cap = uses.iter().any(|u| matches!(&shape.face(u.face).surface,Surface::Plane(f)
                if norm(cross(f.z,keep)) <= 1e-12 && dot(sub(f.o,o),keep).abs() <= tol));
            if !(on_flat && on_cap) { continue }
            found = true;
            let edge = &shape.edges()[i];
            for u in uses {
                let face = shape.face(u.face);
                let pcurve = &face.loops[u.lp][u.at].pcurve;
                for k in 0..=64 {
                    let t = edge.t[0]+(edge.t[1]-edge.t[0])*k as f64/64.;
                    let p = edge.point(t,shape.vertices());
                    let on = face.surface.point(pcurve.at(t,edge,&face.surface,shape.vertices()));
                    let gap = norm(sub(p,on));
                    assert!(gap <= tol,"{name} edge {i} on face {} is {gap:e} off at {t}",u.face.index());
                }
            }
        }
        assert!(found,"{name} has no shared edge on the fitted flat and the leaning cap");
    }
}

/// The two curving roots of brep-bench's spline fin, beveled to chord lengths
/// in their normal sections. The cylindrical coordinates of the wall and the
/// polynomial of the fin give independent checks on the supports and root.
#[test]
fn a_spline_fins_chamfer_has_straight_rulings_and_chord_legs() {
    const LEG: f64 = 0.05;
    let radius = |z: f64| 3.4-0.05*(z-2.).abs().powi(3);
    let fin = |x: f64| { let s = x-2.5; 0.3+s*(0.15-(s-1.)*(0.075+0.05*(s-2.))) };
    let spline = |ts: &[f64],f: &dyn Fn(f64) -> V| {
        ProfileEdge::Spline(Arc::new(cad_kernel::nurbs::interpolate(
            &ts.iter().map(|&t| f(t)).collect::<Vec<_>>(),ts,3).unwrap()))
    };
    let wall = Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![
        ProfileEdge::Line {a:[2.,0.,0.],b:[3.,0.,0.]},
        spline(&[0.,1.,2.,3.,4.],&|z| [radius(z),0.,z]),
        ProfileEdge::Line {a:[3.,0.,4.],b:[2.,0.,4.]},
        ProfileEdge::Line {a:[2.,0.,4.],b:[2.,0.,0.]},
    ]]};
    let wall = revolve(&wall,[0.;3],[0.,0.,1.],std::f64::consts::TAU).unwrap();
    let blade = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![
        spline(&[2.5,3.5,4.5,5.],&|x| [x,-fin(x),0.]),
        ProfileEdge::Line {a:[5.,-fin(5.),0.],b:[5.,fin(5.),0.]},
        spline(&[-5.,-4.5,-3.5,-2.5],&|x| [-x,fin(-x),0.]),
        ProfileEdge::Line {a:[2.5,fin(2.5),0.],b:[2.5,-fin(2.5),0.]},
    ]]};
    let blade = prism(&blade,1.,3.).unwrap();
    let base = combined(&wall,&blade,Op::Union,1e-7).unwrap();
    let tol = tolerance(base.size());
    let fit = 3.*tol;
    let root = |z: f64,sign: f64| {
        let (mut lo,mut hi) = (2.5f64,4.);
        for _ in 0..55 {
            let x = (lo+hi)/2.;
            if x.hypot(fin(x)) < radius(z) { lo = x; } else { hi = x; }
        }
        let x = (lo+hi)/2.;
        let y = fin(x);
        let s = x-2.5;
        let dy = 0.125+0.15*s-0.15*s*s;
        let dr = -0.15*(z-2.)*(z-2.).abs();
        let dx = radius(z)*dr/(x+y*dy);
        ([x,sign*y,z],unit([dx,sign*dy*dx,1.]))
    };
    let mut out = base.clone();
    for sign in [-1.,1.] {
        let piece = cad_kernel::flat_chord_along(&base,root(1.55,sign).0,[LEG;2],None,tol).unwrap();
        piece.check(fit).unwrap();
        for z in [1.,3.] {
            assert!(piece.faces().iter().any(|f| matches!(&f.surface,Surface::Plane(frame)
                if frame.z[2].abs() >= 1.-1e-12 && (frame.o[2]-z).abs() <= tol)),"cap at z={z}");
        }
        let surface = &piece.faces().iter().find(|f| matches!(f.surface,Surface::BSpline(..))).unwrap().surface;
        let Surface::BSpline(_,net) = surface else { unreachable!() };
        assert_eq!(net.dv,1,"linear across each section");
        let [[start,end],[a,b]] = net.domain();
        for z in [1.012,1.2,1.65,2.,2.35,2.8,2.988] {
            let (p,t) = root(z,sign);
            let side = |u| dot(sub(surface.point([u,(a+b)/2.]),p),t);
            assert!(side(start)*side(end) < 0.);
            let (mut lo,mut hi) = (start,end);
            for _ in 0..55 {
                let u = (lo+hi)/2.;
                if side(u).is_sign_positive() == side(start).is_sign_positive() { lo = u; } else { hi = u; }
            }
            let u = (lo+hi)/2.;
            let [pa,pb] = [a,b].map(|v| surface.point([u,v]));
            for q in [pa,pb] {
                assert!(q[2] > 1. && q[2] < 3.,"leg sample {q:?} must be inside the caps");
                let leg = sub(q,p);
                assert!(dot(leg,t).abs() <= fit,"leg at {z} leaves the normal section");
                assert!((norm(leg)-LEG).abs() <= fit,"leg at {z} has length {}",norm(leg));
            }
            let wall_error = |q: V| (q[0].hypot(q[1])-radius(q[2])).abs();
            let (wall,blade) = if wall_error(pa) < wall_error(pb) { (pa,pb) } else { (pb,pa) };
            assert!(wall_error(wall) <= fit && sign*(wall[1]-p[1]) > 0.,"wall leg at {z}: {wall:?}");
            assert!((sign*blade[1]-fin(blade[0])).abs() <= fit && blade[0] > p[0],"fin leg at {z}: {blade:?}");
            let mid = surface.point([u,(a+b)/2.]);
            assert!(norm(sub(mid,scale(add(pa,pb),0.5))) <= tol,"ruling at {z} is not straight");
        }
        out = combined(&out,&piece,Op::Union,0.).unwrap();
    }
    out.check(fit).unwrap();
    // Independent volume of brep-bench's OCCT STEP, integrated by BRepGProp at 1e-11.
    assert!((volume(&out)-89.63590316907471).abs() <= 2e-6,"volume {}",volume(&out));
}

/// A 60-degree corner with unequal legs, selected by its first support.
#[test]
fn chord_legs_at_an_oblique_corner_make_the_section_triangle() {
    let tip = [2.,12f64.sqrt(),0.];
    let ends = [[0.;3],[4.,0.,0.],tip,[0.;3]];
    let profile = Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![
        ends.windows(2).map(|ends| ProfileEdge::Line {a:ends[0],b:ends[1]}).collect()
    ]};
    let body = prism(&profile,0.,2.).unwrap();
    let tol = tolerance(body.size());
    let piece = cad_kernel::flat_chord_along(&body,[0.,0.,1.],[0.25,0.5],Some([1.,0.,1.]),tol).unwrap();
    piece.check(tol).unwrap();
    for p in [[0.25,0.,0.],[0.25,tip[1]/8.,0.]] {
        assert!(piece.vertices().iter().any(|v| norm(sub(v.point(),p)) <= tol),"missing chord endpoint {p:?}");
    }
    let expected = 0.25*0.5*(std::f64::consts::PI/3.).sin();
    assert!((volume(&piece)-expected).abs() <= tol);
    worked(&body,&piece,Op::Cut);
}

/// **A chord chamfer wider than its faces is refused, naming that**: a leg past a drum's axis, one no
/// point of its face is as far as, and one along a wave whose crest the straight line between the legs
/// goes through, where the flat of the distances bends round it and is built.
#[test]
fn a_chord_chamfer_wider_than_its_faces_is_refused_by_name() {
    let refused = |b: &Brep,at: V,legs: [f64;2],on: V| {
        let e = cad_kernel::flat_chord_along(b,at,legs,Some(on),tolerance(b.size())).expect_err("a chord wider than its face");
        assert!(e.msg.contains("is wider than a face holds"),"{e}");
    };
    let drum = turned(straight(&[[0.,0.],[5.,0.],[5.,10.],[0.,10.],[0.,0.]]),std::f64::consts::TAU);
    refused(&drum,[5.,0.,10.],[6.,0.8],[4.,0.,10.]);
    // (a sector's upright edge: no two points of the drum's side stand farther apart than 10 in a section)
    let sector = turned(straight(&[[0.,0.],[5.,0.],[5.,10.],[0.,10.],[0.,0.]]),2.);
    refused(&sector,[5.,0.,5.],[11.,0.3],[5.*0.5f64.cos(),5.*0.5f64.sin(),5.]);

    let wave = BSpline::new(3,clamped(3),vec![[0.,0.,0.],[3.,1.5,0.],[7.,-1.5,0.],[10.,0.,0.]]).unwrap();
    let line = |a: V,b: V| ProfileEdge::Line {a,b};
    let wall = prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![ProfileEdge::Spline(Arc::new(wave.clone())),
        line([10.,0.,0.],[10.,3.,0.]),line([10.,3.,0.],[0.,3.,0.]),line([0.,3.,0.],[0.;3])]]},0.,2.).unwrap();
    let (at,on) = ([0.,0.,1.],wave.point(0.1));
    let tol = tolerance(wall.size());
    worked(&wall,&cad_kernel::flat_chord_along(&wall,at,[0.3;2],Some(on),tol).unwrap(),Op::Cut);
    worked(&wall,&flat_along(&wall,at,[2.,0.3],Some(on),tol).unwrap(),Op::Cut);
    refused(&wall,at,[2.,0.3],on);
}
