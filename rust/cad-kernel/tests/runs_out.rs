//! **A fillet whose own edge runs out while an edge still holds its ball** (#1969).
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{block,disc,prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,V};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// A barrel of 40 about `x`, and across it a rib 8 wide whose top comes down from `(40, 80)` to `top`, its top's
/// edges rounded 2, its end from there down to `(foot, 0)`.
fn rib(top: [f64;2],foot: f64) -> Brep {
    let barrel = prism(&disc([0.,0.,0.],[1.,0.,0.],40.),0.,140.).unwrap();
    let at = [[40.,0.],[40.,80.],top,[foot,0.]];
    let p = |i: usize| [at[i%4][0],-4.,at[i%4][1]];
    let edges = (0..4).map(|i| ProfileEdge::Line {a:p(i),b:p(i+1)}).collect();
    let mut rib = named(prism(&Profile {origin:p(0),normal:[0.,1.,0.],loops:vec![edges],names:vec![]},0.,8.).unwrap());
    for y in [-4.,4.] {
        let round = roll(&rib,[0.5*(40.+top[0]),y,0.5*(80.+top[1])],2.,tolerance(rib.size())).unwrap();
        rib = named(combined(&rib,&round.piece,Op::Cut,0.).unwrap());
    }
    named(combined(&barrel,&rib,Op::Union,0.).unwrap())
}

/// What a ball of `r` leaves in front of that rib's end, worked out of the ball alone: its centre on the barrel
/// grown by `r`, as far along `x` as the end, the edge it comes to, the top or the round of 2 lets it; and over
/// each point of the barrel in front of the end, how high the lowest of the balls stands, the end itself where it
/// overhangs, and what stands between the end and the balls above where they touch it.
fn by_balls(top: [f64;2],foot: f64,r: f64) -> f64 {
    let (lean,rho) = ((top[0]-foot)/top[1],2.);
    let (run,fall) = (top[0]-40.,80.-top[1]);
    let slope = run.hypot(fall);
    let (d,n) = ([run/slope,-fall/slope],[fall/slope,run/slope]);
    let up = (1.+lean*lean).sqrt();
    let (out,along) = ([1./up,-lean/up],[lean/up,1./up]);
    // the axis of the round of 2, at y = 2, and the height of its top over the end's plane (`s` up it from z = 0)
    let axis = [top[0]-rho*n[0],top[1]-rho*n[1]];
    let high = |y: f64| {
        let h = if y <= 2. { rho } else { (rho*rho-(y-2.)*(y-2.)).max(0.).sqrt() };
        (h-(foot-axis[0])*n[0]+axis[1]*n[1])/(along[0]*n[0]+along[1]*n[1])
    };
    let behind = |x: f64,z: f64| (x-foot)*out[0]+z*out[1] <= 0.;
    // the ball over the barrel at `a` round it
    let centre = |a: f64| -> [f64;3] {
        let (y,z) = ((40.+r)*a.sin(),(40.+r)*a.cos());
        // on the top's plane, or on the round: where that touch is the rib's own
        if y <= 2. {
            let x = top[0]+(r-(z-top[1])*n[1])/n[0];
            if behind(x-r*n[0],z-r*n[1]) { return [x,y,z] }
        } else {
            let w = ((rho+r)*(rho+r)-(y-2.)*(y-2.)).sqrt();
            let x = axis[0]+(w-(z-axis[1])*n[1])/n[0];
            let by = |c: f64,a: f64| c-(c-a)*r/(rho+r);
            let on = (x-axis[0])*d[0]+(z-axis[1])*d[1];
            if behind(by(x,axis[0]+on*d[0]),by(z,axis[1]+on*d[1])) { return [x,y,z] }
        }
        // against the end, or the edge it comes to
        let far = |x: f64| {
            let (h,s) = ((x-foot)*out[0]+z*out[1],(x-foot)*along[0]+z*along[1]);
            if s <= high(y) { return h }
            let off = |t: f64| (t-y).hypot(high(t)-s);
            let (mut lo,mut hi) = ((y-2.*r).max(0.),4f64.min(y+2.*r));
            for _ in 0..70 {
                let (p,q) = (lo+0.382*(hi-lo),hi-0.382*(hi-lo));
                if off(p) < off(q) { hi = q } else { lo = p }
            }
            h.hypot(off(0.5*(lo+hi)))
        };
        let (mut lo,mut hi) = (foot+lean*z,top[0]+10.);
        for _ in 0..60 { let m = 0.5*(lo+hi); if far(m) < r { lo = m } else { hi = m } }
        [lo,y,z]
    };
    const BALLS: usize = 1000;
    const ACROSS: usize = 600;
    const ALONG: usize = 300;
    let balls: Vec<[f64;3]> = (0..=BALLS).map(|i| centre((3.999f64/40.).asin()*i as f64/BALLS as f64*if r > 1. { 1.4 } else { 0.95 }))
        .filter(|c| c.iter().all(|x| x.is_finite())).collect();
    // each one's touch on the barrel, and the last of them in front of the end
    let touch: Vec<[f64;2]> = balls.iter().map(|c| [c[0],c[1]*40./(40.+r)]).collect();
    let end = touch.iter().rposition(|t| t[0] > foot+lean*(1600.-t[1]*t[1]).sqrt()).unwrap();
    assert!(end < touch.len()-1,"the ball still stands in front of the end at the last read");
    let tip = touch[end][1];
    let mut total = 0.;
    for j in 0..ALONG {
        let y = (j as f64+0.5)/ALONG as f64*tip;
        let ground = (1600.-y*y).sqrt();
        let i = touch.iter().position(|t| t[1] >= y).unwrap().max(1);
        let (a,b) = (touch[i-1],touch[i]);
        let (from,to) = (foot+lean*ground,a[0]+(b[0]-a[0])*(y-a[1])/(b[1]-a[1]));
        let near: Vec<_> = balls.iter().filter(|c| (c[1]-y).abs() < r).collect();
        let (mut last,mut over) = (f64::INFINITY,lean > 0.);
        for k in 0..ACROSS {
            let x = from+(to-from)*(k as f64+0.5)/ACROSS as f64;
            let end = if lean > 0. { (x-foot)/lean } else { f64::INFINITY };
            let (mut low,mut top) = (f64::INFINITY,f64::NEG_INFINITY);
            for c in &near {
                let q = r*r-(x-c[0]).powi(2)-(y-c[1]).powi(2);
                if q > 0. { low = low.min(c[2]-q.sqrt()); top = top.max(c[2]+q.sqrt()); }
            }
            let mut stands = if low.min(end).is_finite() { (low.min(end)-ground).max(0.) } else { 0. };
            if over && top.is_finite() {
                let gap = end-top;
                if gap <= 0. || gap > last { over = false } else { stands += gap; last = gap; }
            }
            total += stands*(to-from)/ACROSS as f64*tip/ALONG as f64;
        }
    }
    2.*total
}

/// The thinnest of a body's faces: twice its area over the length round it.
fn thinnest(b: &Brep) -> f64 {
    let long = |e: usize| {
        let ed = &b.edges()[e];
        let p: Vec<V> = (0..=32).map(|i| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/32.,b.vertices())).collect();
        p.windows(2).map(|w| cad_kernel::util::space::distance(w[0],w[1])).sum::<f64>()
    };
    b.faces().iter().map(|f| 2.*area(b,f)/f.loops.iter().flatten().map(|c| long(c.edge.index())).sum::<f64>()).fold(f64::INFINITY,f64::min)
}

/// **A fill goes on over the round its edge comes down by** (#1969): the foot of a rib's end, held by the end's top
/// edge, which the top's rounds bring down to the barrel — half proud of it, upright and leaning, at three radii, and
/// 2 proud, where the ball comes well past the rib's side. Each closed and sound, as much as its balls leave, and with no
/// face a micron thin.
#[test]
fn a_ball_goes_on_over_the_round_its_edge_comes_down_by() {
    for (top,foot,radii) in [([100.,40.5],100.,&[0.2,0.4,2.][..]),([100.,40.5],80.,&[0.2,0.4,2.]),([97.,42.],97.,&[2.])] {
        let body = rib(top,foot);
        let tol = tolerance(body.size());
        for &r in radii {
            let x = foot+(top[0]-foot)*40./top[1];
            let round = roll(&body,[x,0.,40.],r,tol).unwrap_or_else(|e| panic!("{top:?} foot {foot}, r {r}: {e}"));
            let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
            after.check(10.*tol).unwrap();
            let (adds,balls) = (volume(&after)-volume(&body),by_balls(top,foot,r));
            assert!((adds-balls).abs() < 3e-4*balls,"{top:?} foot {foot}, r {r}: adds {adds}, the balls {balls}");
            assert!(thinnest(&after) > 1e-3,"{top:?} foot {foot}, r {r}: a face {} thin",thinnest(&after));
        }
    }
}

/// How far the slope over a vane's toe falls in `x`, and how long its normal is.
const FALL: f64 = 5./6.;

/// What a ball of 2 leaves along the side of a vane `h` tall at its toe, `x = 90`, whose top rises from there by
/// `FALL`, in front of the last 8 of it, worked out of the balls alone: their centres 2 up, and 2 from the side or from
/// the top's edge; over each point of the side, how far out the nearest of them stands.
fn under_the_slope(h: f64) -> f64 {
    let long = FALL.hypot(1.);
    let over = |c: f64| ((2.-(h+FALL*(90.-c)))/long).clamp(0.,2.);
    let last = 90.+(2.*long-2.+h)/FALL;
    let gauss = [(-0.861136311594053,0.347854845137454),(-0.339981043584856,0.652145154862546),
        (0.339981043584856,0.652145154862546),(0.861136311594053,0.347854845137454)];
    const ROUND: usize = 1000;
    let turns: Vec<(f64,f64)> = (0..=ROUND).map(|i| (std::f64::consts::PI*(i as f64/ROUND as f64-0.5)).sin_cos()).collect();
    let out = |x: f64,z: f64| {
        let wide = (4.-(2.-z)*(2.-z)).max(0.).sqrt();
        turns.iter().map(|&(s,c)| (x+wide*s,c)).filter(|x| x.0 <= last)
            .map(|(x,c)| (4.-over(x).powi(2)).max(0.).sqrt()-wide*c).fold(f64::INFINITY,f64::min).max(0.)
    };
    let mut total = 0.;
    for i in 0..40 {
        // (finer toward the toe; `z` by its root, the fill's foot coming to the floor tangent)
        let at = |i: usize| 90.-8.*(1.-i as f64/40.).powi(2);
        let (a,b) = (at(i),at(i+1));
        for (u,w) in gauss {
            let x = 0.5*(a+b)+0.5*(b-a)*u;
            for j in 0..40 {
                for (v,y) in gauss {
                    let s = (j as f64+0.5+0.5*v)/40.;
                    total += w*y*0.25*(b-a)/40.*4.*s*out(x,2.*s*s);
                }
            }
        }
    }
    total
}

/// **And over a slope that comes down to a toe lower than the ball** (#1969): the slope's edge holds the ball until it
/// rests on the slope itself, short of the toe, the run's sections all but standing still there; what is left under the
/// last of them is filled, to the toe's own face, which cuts it off.
#[test]
fn a_ball_goes_on_over_a_slope_down_to_a_low_toe() {
    for h in [0.5,0.3,0.1,1e-2,1e-4] {
        let plate = block([0.,-30.,-3.],[100.,30.,0.]).unwrap();
        let at = [[20.,0.],[90.,0.],[90.,h],[90.-(28.-h)/FALL,28.],[20.,28.]];
        let p = |i: usize| [at[i%5][0],-2.,at[i%5][1]];
        let edges = (0..5).map(|i| ProfileEdge::Line {a:p(i),b:p(i+1)}).collect();
        let vane = prism(&Profile {origin:p(0),normal:[0.,1.,0.],loops:vec![edges],names:vec![]},0.,4.).unwrap();
        let body = named(combined(&plate,&vane,Op::Union,0.).unwrap());
        let tol = tolerance(body.size());
        let round = roll(&body,[55.,-2.,0.],2.,tol).unwrap_or_else(|e| panic!("{h}: {e}"));
        let after = combined(&body,&round.piece,Op::Union,0.).unwrap();
        after.check(10.*tol).unwrap();
        let balls = (1.-std::f64::consts::FRAC_PI_4)*4.*62.+under_the_slope(h);
        let adds = volume(&after)-volume(&body);
        assert!((adds-balls).abs() < 1e-4,"{h}: adds {adds}, the balls {balls}");
    }
}
