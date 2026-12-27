//! **A ball whose contact runs off its face across a tangent seam the whole of its run** (#1161
//! item 4, brep-bench's benchy, its roof's underside rim at the back): a slab over a house whose
//! wall stands nearer the slab's side than the eaves' round and the rim's ball together reach.
//! The rim's ball touches the eaves' round from one end of its run to the other, where the run
//! goes on tangent round the slab's corners: the round is a prism on a section of closed form.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::build::{prism,Profile,ProfileEdge};
use cad_kernel::fillet::roll;
use cad_kernel::geom::{tolerance,Frame,Rigid,Surface};
use cad_kernel::props::{area,volume};
use cad_kernel::topo::Brep;
use std::f64::consts::PI;
use crate::common::rounds::rolled_over;

/// The rim's ball, the eaves' and the corners round the slab's side.
const R: f64 = 0.5;
const E: f64 = 1.;
const CORNER: f64 = 3.;
/// The house's wall under the slab's side `x = 0`, straight past the slab's side's stretch
/// `|y| ≤ Y` where the eaves' ball touches it (its corners rounded to 0.5 from `|y| = 4.2`, the
/// house leaning `LEAN` about the `x` axis): the underside between the slab's side and the eaves'
/// round `W − E` wide, less than the ball's touch `R` off the side, and as narrow round the corners.
const W: f64 = 1.2;
const Y: f64 = 4.;
const LEAN: f64 = 10.*PI/180.;

fn named(mut b: Brep) -> Brep {
    b.rename_faces(|i,n| *n = format!("face {i}").into());
    b
}

/// The rectangle `[x0, x1] × [y0, y1]` in `z = 0`, its corners rounded to `c`, its side `x = x0`
/// in two at `y = 0` where `split`, carried from `z0` to `z1`.
fn rounded(x: [f64;2],y: [f64;2],c: f64,z: [f64;2],split: bool) -> Brep {
    let ([x0,x1],[y0,y1]) = (x,y);
    let line = |a: [f64;2],b: [f64;2]| ProfileEdge::Line {a:[a[0],a[1],0.],b:[b[0],b[1],0.]};
    let arc = |o: [f64;2],from: f64| ProfileEdge::Arc {frame:Frame::new([o[0],o[1],0.],[0.,0.,1.],[from.cos(),from.sin(),0.]),r:c,
        span:Some([0.,PI/2.])};
    let mut edges = vec![arc([x0+c,y0+c],PI),line([x0+c,y0],[x1-c,y0]),arc([x1-c,y0+c],-PI/2.),line([x1,y0+c],[x1,y1-c]),
        arc([x1-c,y1-c],0.),line([x1-c,y1],[x0+c,y1]),arc([x0+c,y1-c],PI/2.)];
    // (the split side's half to `y = 0` first: the house's edges, and so the eaves' closed crease,
    // start there)
    if split { edges.insert(0,line([x0,0.],[x0,y0+c])); edges.insert(0,line([x0,y1-c],[x0,0.])) }
    else { edges.insert(0,line([x0,y1-c],[x0,y0+c])) }
    prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![edges],names:vec![]},z[0],z[1]).unwrap()
}

/// The slab `0 ≤ z ≤ 4` over the house, its walls rounded into the slab's underside by `E` round
/// the house: one closed crease, smooth across the house's corners, whose lean puts their seams in
/// other sections than the crease's vertices.
fn eaved() -> Brep { eaved_to(4.2) }

/// `eaved`, the house's wall straight to `|y| = straight` before it leans.
fn eaved_to(straight: f64) -> Brep {
    let slab = rounded([0.,12.],[-Y-CORNER,Y+CORNER],CORNER,[0.,4.],false);
    let house = rounded([W,10.],[-straight-0.5,straight+0.5],0.5,[-5.,2.5],true).moved(&Rigid::turn([0.;3],[1.,0.,0.],LEAN));
    let body = named(combined(&slab,&house,Op::Union,0.).unwrap());
    let tol = tolerance(body.size());
    let eaves = roll(&body,[W,1.,0.],E,tol).unwrap();
    assert!(eaves.concave);
    named(combined(&body,&eaves.piece,Op::Union,0.).unwrap())
}

/// The ball's centre in the section `(x, z)`: `R` off the side, `R + E` off the eaves' axis
/// `(W − E, −E)`.
fn centre() -> [f64;2] { [R,-E+((R+E).powi(2)-(R-(W-E)).powi(2)).sqrt()] }

/// **What the rim takes off a section**: the region from the ball's touch on the side down to the
/// corner, along the underside to the eaves' seam, round the eaves to the ball's touch there and
/// back round the ball — by Green's theorem, `½∮ x dz − z dx`, each arc's share
/// `½ (r² Δθ + cₓ r Δsin θ − c_z r Δcos θ)`.
fn section() -> f64 {
    let arc = |c: [f64;2],r: f64,t0: f64,t1: f64| 0.5*(r*r*(t1-t0)+c[0]*r*(t1.sin()-t0.sin())-c[1]*r*(t1.cos()-t0.cos()));
    let c = centre();
    let q = [W-E,-E];
    let to_q = (q[1]-c[1]).atan2(q[0]-c[0]);
    let to_c = (c[1]-q[1]).atan2(c[0]-q[0]);
    arc(q,E,PI/2.,to_c)+arc(c,R,to_q.rem_euclid(2.*PI),PI)
}

type V = [f64;3];

/// What the rim's ball takes rolled the whole way round the slab, by its sections alone
/// (`rolled_over`): its centre `R` within the slab's sides and as far within the material of its
/// underside and the eaves, whose surface is where a ball of `E` with room under the slab and
/// beside the leaning house comes: over the centres in the plane `z = −E`, outside a ring that is
/// the house's outline `E` out, drawn out along `y` by the lean.
fn taken_round() -> f64 {
    // the ring: a rounded rectangle about `o`, half sides `h` to its corners' centres, `y` drawn out
    let (o,h,out,k) = ([0.5*(W+10.),E*LEAN.tan()],[0.5*(10.-W)-0.5,4.2],0.5+E,1./LEAN.cos());
    // the way from `[x, y]` within it to its nearest point, how far, and the piece that is on (read
    // in one quarter: it is its own mirror image both ways)
    let ring = |p: [f64;2]| -> ([f64;2],f64,usize) {
        let s = [0,1].map(|i| if p[i] < o[i] { -1. } else { 1. });
        let q = [0,1].map(|i| (p[i]-o[i])*s[i]);
        let at = |a: f64| { let (sin,cos) = a.sin_cos(); [h[0]+out*cos,(h[1]+out*sin)*k] };
        // (Newton's steps to where the way there is square to the corner's arc)
        let mut a: f64 = 0.25*PI;
        for _ in 0..30 {
            let ((sin,cos),x) = (a.sin_cos(),at(a));
            let (w,t,b) = ([x[0]-q[0],x[1]-q[1]],[-out*sin,out*cos*k],[-out*cos,-out*sin*k]);
            let (f,g) = (w[0]*t[0]+w[1]*t[1],t[0]*t[0]+t[1]*t[1]+w[0]*b[0]+w[1]*b[1]);
            let next = (if g > 0. { a-f/g } else { a-f.signum()*0.1 }).clamp(0.,0.5*PI);
            let by = (next-a).abs();
            a = next;
            if by < 1e-14 { break }
        }
        let quarter = usize::from(s[0] > 0.)+2*usize::from(s[1] > 0.);
        [([h[0]+out,q[1].min(h[1]*k)],1+quarter%2),([q[0].min(h[0]),(h[1]+out)*k],3+quarter/2),(at(a),5+quarter)].into_iter()
            .map(|(x,piece)| { let w = [x[0]-q[0],x[1]-q[1]]; ([w[0]*s[0],w[1]*s[1]],w[0].hypot(w[1]),piece) })
            .min_by(|a,b| a.1.total_cmp(&b.1)).unwrap()
    };
    // whether the ball of `E` has room with its centre there
    let room = |p: [f64;2]| {
        let q = [(p[0]-o[0]).abs()-h[0],(p[1]-o[1]).abs()/k-h[1]];
        q[0].max(q[1]) >= out || q[0].max(0.).hypot(q[1].max(0.)) >= out
    };
    let under = |p: V| -> (V,f64,usize) {
        if room([p[0],p[1]]) { return ([0.,0.,-1.],p[2],0) }
        let (w,_,piece) = ring([p[0],p[1]]);
        let w = [w[0],w[1],-E-p[2]];
        let d = (w[0]*w[0]+w[1]*w[1]+w[2]*w[2]).sqrt();
        (w.map(|x| x/d),d-E,piece)
    };
    let (hx,hy,mx) = (6.-CORNER,Y,6.);
    let within = |p: V| -> (V,f64) {
        let (dx,dy) = (p[0]-mx,p[1]);
        let q = [dx.abs()-hx,dy.abs()-hy];
        let far = q[0].max(0.).hypot(q[1].max(0.));
        if far > 0. { ([dx.signum()*q[0].max(0.)/far,dy.signum()*q[1].max(0.)/far,0.],CORNER-far) }
        else if q[0] > q[1] { ([dx.signum(),0.,0.],CORNER-q[0]) } else { ([0.,dy.signum(),0.],CORNER-q[1]) }
    };
    // round the rim by its length, from the middle of the side `x = 0` toward `y > 0`
    let c = CORNER-R;
    let quarter = 0.5*PI*c;
    let plan = [hy,quarter,2.*hx,quarter,2.*hy,quarter,2.*hx,quarter,hy];
    let on = |s: f64| -> V {
        let corner = |x: f64,y: f64,a: f64| [x+c*a.cos(),y+c*a.sin()];
        let (mut t,mut k) = (s,0);
        while k < 8 && t > plan[k] { t -= plan[k]; k += 1; }
        let [x,y] = match k {
            0 => [mx-hx-c,t],1 => corner(mx-hx,hy,PI-t/c),2 => [mx-hx+t,hy+c],3 => corner(mx+hx,hy,0.5*PI-t/c),
            4 => [mx+hx+c,hy-t],5 => corner(mx+hx,-hy,-t/c),6 => [mx+hx-t,-hy-c],7 => corner(mx-hx,-hy,-0.5*PI-t/c),
            _ => [mx-hx-c,t-hy],
        };
        let (mut lo,mut hi) = (-E,3.);
        for _ in 0..100 { let m = 0.5*(lo+hi); if under([x,y,m]).1 < R { lo = m } else { hi = m } }
        [x,y,0.5*(lo+hi)]
    };
    let to = |far: &dyn Fn(V) -> f64,o: V,w: V| {
        let mut t = 0.;
        for _ in 0..400 { let d = far([0,1,2].map(|i| o[i]+t*w[i])); t += d; if d < 1e-12 || t > 50. { break } }
        t
    };
    // (summed between where the plan turns and where the ball passes from one piece to another)
    let mut turns = vec![0.];
    for l in plan { turns.push(turns[turns.len()-1]+l); }
    let end = turns[9];
    let piece = |s: f64| under(on(s)).2;
    for k in 0..1500 {
        let [mut lo,mut hi] = [k,k+1].map(|k| end*k as f64/1500.);
        let first = piece(lo);
        if first == piece(hi) { continue }
        for _ in 0..60 { let m = 0.5*(lo+hi); if piece(m) == first { lo = m } else { hi = m } }
        turns.push(0.5*(lo+hi));
    }
    turns.sort_by(f64::total_cmp);
    turns.dedup_by(|a,b| (*a-*b).abs() < 1e-9);
    turns.windows(2).map(|s| rolled_over(&on,[s[0],s[1]],[&|p| within(p).0,&|p| under(p).0],
        [&|o,w| to(&|p| within(p).1,o,w),&|o,w| to(&|p| under(p).1,o,w)],R,&[],&[])).sum()
}

/// **The ball rolls on the eaves' round the whole run, and on round the slab** (#948): the underside
/// between the slab's side and the eaves `W − E` wide, narrower than its touch, it touches the side
/// and the eaves' round from one end of the run to the other. Each end is a tangent seam with a
/// corner's cylinder which its contact crosses in another section than the crease's vertex, so the
/// run is the whole smooth crease, round the slab and back over the line at the wall's vertex
/// `y = 0` where the eaves' sheet, closed round the house and not periodic, joins itself. Along the
/// run its spine is the closed form's centre to 1e-7, and it takes off the section of closed form
/// over `|y| ≤ Y` to 1e-8 of the slab, cut to it; and whole, what the ball's sections take.
#[test]
fn a_rim_whose_ball_touches_the_eaves_the_whole_run_rolls_on_them_end_to_end() {
    let body = eaved();
    let tol = tolerance(body.size());
    let rim = roll(&body,[0.,1.,0.],R,tol).unwrap();
    assert!(!rim.concave);
    let after = combined(&body,&rim.piece,Op::Cut,0.).unwrap();
    after.check(10.*tol).unwrap();
    let c = centre();
    let [a,z] = rim.spine.domain();
    let mut read = 0;
    for i in 0..=2000 {
        let p = rim.spine.point(a+(z-a)*i as f64/2000.);
        if p[1].abs() > Y || p[0] > 6. { continue }
        read += 1;
        let off = (p[0]-c[0]).hypot(p[2]-c[1]);
        assert!(off <= 1e-7,"the spine at y = {} stands {off:e} off the ball's centre",p[1]);
    }
    assert!(read > 100,"the spine along the run: {read} points");
    // the run alone: what is taken over `|y| ≤ Y` beside the side `x = 0`
    let near = |b: &Brep| {
        let slab = prism(&Profile {origin:[0.;3],normal:[0.,0.,1.],names:vec![],loops:vec![vec![
            ProfileEdge::Line {a:[-1.,-Y,0.],b:[3.,-Y,0.]},ProfileEdge::Line {a:[3.,-Y,0.],b:[3.,Y,0.]},
            ProfileEdge::Line {a:[3.,Y,0.],b:[-1.,Y,0.]},ProfileEdge::Line {a:[-1.,Y,0.],b:[-1.,-Y,0.]}]]},-2.,3.).unwrap();
        volume(&combined(b,&named(slab),Op::Common,0.).unwrap())
    };
    let (want,got) = (2.*Y*section(),near(&body)-near(&after));
    assert!((got-want).abs() <= 1e-8*body.size(),"the rim takes off {got}, not {want} ({:e}), along the run",got-want);
    let (want,got) = (taken_round(),volume(&body)-volume(&after));
    assert!((got-want).abs() <= 1e-6*want,"the rim takes off {got} round the slab, its sections {want} ({:e})",got-want);
}

/// **Two runs whose ball stands on the eaves where one hands over to the other end on one arc**:
/// the house's wall straight only to `|y| = 3.7`, the eaves already round its corner where the
/// slab's side goes on tangent round the slab's corner at `|y| = 4`, the strip of underside there
/// still narrower than the ball's touch. The side's run and the corner's each end in the section
/// of the ball on the eaves there — one ball, its arc's plane leaning off the plane of the ball the
/// underside would hold, which cuts the two canals, parting beyond it, along two curves — so cut
/// both from the slab they meet along one arc: no face of the result smaller than a thousandth of
/// a square millimetre (before, a lens between the two curves).
#[test]
fn a_rims_runs_handing_over_on_the_eaves_end_on_one_arc() {
    let body = eaved_to(3.7);
    let tol = tolerance(body.size());
    let at = [[0.,1.,0.],[CORNER*(1.-0.5f64.sqrt()),Y+CORNER*0.5f64.sqrt(),0.]];
    let runs: Vec<_> = at.iter().map(|&p| roll(&body,p,R,tol).unwrap()).collect();
    let mut after = body.clone();
    for run in &runs {
        assert!(!run.concave);
        after = combined(&after,&run.piece,Op::Cut,0.).unwrap();
    }
    after.check(10.*tol).unwrap();
    let least = after.faces().iter().map(|f| area(&after,f)).fold(f64::INFINITY,f64::min);
    assert!(least > 1e-3,"a face of {least:e} mm² is left where the runs meet");
}
