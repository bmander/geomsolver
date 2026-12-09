//! **Loci in a patch's domain, and a sheet meeting itself** (#780 L1, docs/swept-solid-design.md
//! §3 and step 6, `brep::swept::closed`): a ball screwed through more than a turn at a lead short
//! of its diameter sweeps a pipe that comes back onto itself (X5). Entered stretch by stretch, each
//! meeting itself nowhere, the pipe's stretches meet pairwise in closed form — along the helices of
//! the points of its circle the screw carries onto one another a turn on (`blend::Pipe::returns`),
//! and round the circle where two abut — and the arrangement and membership do the rest. Held to a
//! volume worked apart from the build in the screw's helical coordinates, to a Monte Carlo of the
//! sweep's definition, and to membership.
use cad_kernel::geom::{Carry,Frame};
use cad_kernel::blend::Pipe;
use cad_kernel::props::volume;
use cad_kernel::swept::closed::closed;
use cad_kernel::trajectory::{Screw,Trajectory};
use std::f64::consts::TAU;

/// The screw about the world's `z` turning `theta` and rising `k` a radian over the roll `[0, 1]`.
fn screw(theta: f64,k: f64) -> Trajectory {
    Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:theta,advance:TAU*k*theta})
}

/// Where a concave `f` is most over `[a, b]`, and how much (`roots::brent` on `−f`, its ends read
/// too).
fn most(a: f64,b: f64,f: &dyn Fn(f64) -> f64) -> (f64,f64) {
    let least = cad_kernel::util::roots::brent(&|x| -f(x),a,b,1e-14*(1.+a.abs().max(b.abs())),200,|_,_| false);
    [(least.at,-least.value),(a,f(a)),(b,f(b))].into_iter().fold((a,f64::NEG_INFINITY),|m,x| if x.1 > m.1 { x } else { m })
}

/// **The volume a ball of radius `r` about `(d, 0, 0)` sweeps screwed about the world's `z` through
/// `theta` radians, rising `k` a radian, by the circles about the axis** (#880 T1), apart from the
/// kernel and from `swept_volume`, which takes the ball clear of the axis: this one any ball, the
/// pipe folding or not. On the circle of radius `ρ` at height `z`, the ball screwed through `φ`
/// covers the arc about `φ` where `cos(ψ − φ) ≥ c(φ) = (ρ² + d² + (z − kφ)² − r²)/2ρd`, of
/// half-width `w = acos c`, every point where `c ≤ −1`, none where `c > 1`. Over the rolls with `c
/// ≤ 1`, one stretch, the arcs run together into `[min (φ − w), max (φ + w)]` of the unwrapped
/// angle, so the circle is covered `min(L, 2π)` of its `2π`: each extreme sampled at 256 rolls and
/// polished by Brent's method (`most`). The volume is `∫ ρ ∫ min(L, 2π) dz dρ`, each integral cut
/// where its integrand's make-up changes — over `z` where the rolls reach a circle's height, where
/// the end poses stop clamping them and where whole circles start and stop; over `ρ` at `|r − d|`
/// and where the stretches of circles covered all round change in number — and each piece's
/// square-root ends tamed (`swept_slid::tamed`). (Uncut, the halving was fooled by where a circle's
/// coverage begins, which moves with `ρ`, and by where a stretch covered all round is born: the
/// bench's ball read 1e-6 low, and the ball screwed tighter than its radius 4.2e-7 apart between
/// 1e-9 and 1e-10.)
pub(crate) fn swept_by_circles(r: f64,d: f64,k: f64,theta: f64,tol: f64) -> f64 {
    // the half-height `s` of the rolls' reach of the circle of radius `ρ`, where they reach it:
    // `(z − kφ)² ≤ s² = r² − (ρ − d)²`, the rolls with `c ≤ 1`
    let span = |rho: f64| { let reach = r*r-(rho-d)*(rho-d); (reach > 0.).then(|| reach.sqrt()) };
    // `L`, the arcs' run unwrapped (`2π` where a roll covers the circle whole)
    let run = |rho: f64,z: f64| -> f64 {
        let Some(s) = span(rho).filter(|_| rho > 0.) else { return 0. };
        let (lo,hi) = (((z-s)/k).max(0.),((z+s)/k).min(theta));
        if !(hi > lo) { return 0. }
        // a roll with `c ≤ −1` covers the whole circle: `(z − kφ)² ≤ r² − (ρ + d)²`
        let whole = r*r-(rho+d)*(rho+d);
        if whole >= 0. { let s = whole.sqrt(); if ((z-s)/k).max(0.) <= ((z+s)/k).min(theta) { return TAU } }
        let w = |phi: f64| { let zb = z-k*phi; ((rho*rho+d*d+zb*zb-r*r)/(2.*rho*d)).clamp(-1.,1.).acos() };
        let extreme = |f: &dyn Fn(f64) -> f64| -> f64 {
            let n = 256;
            let i = (0..=n).max_by(|&i,&j| f(lo+(hi-lo)*i as f64/n as f64).total_cmp(&f(lo+(hi-lo)*j as f64/n as f64))).unwrap();
            let at = |i: usize| lo+(hi-lo)*i.min(n) as f64/n as f64;
            most(at(i.saturating_sub(1)),at(i+1),f).1
        };
        extreme(&|phi| phi+w(phi))+extreme(&|phi| w(phi)-phi)
    };
    let covered = |rho: f64,z: f64| run(rho,z).min(TAU);
    // over `z`, cut where the circle's make-up changes: where the rolls first and last reach its
    // height (`±s` past the ends' heights), where the end poses stop clamping them, and where whole
    // circles start and stop — each piece's square-root ends tamed
    let share = 0.1*tol/(d+r);
    let along = |rho: f64| -> f64 {
        let Some(s) = span(rho) else { return 0. };
        let top = k*theta;
        let mut cuts = vec![-s,s,top-s,top+s];
        let whole = r*r-(rho+d)*(rho+d);
        if whole > 0. { let w = whole.sqrt(); cuts.extend([-w,w,top-w,top+w]) }
        cuts.retain(|&z| z >= -s && z <= top+s);
        cuts.sort_by(f64::total_cmp);
        cuts.windows(2).map(|w| crate::swept_slid::tamed(w[0],w[1],share*(w[1]-w[0])/(top+2.*s),&|z| covered(rho,z))).sum()
    };
    // over `ρ`, cut at `|r − d|` and where the stretches along `z` of circles covered all round by
    // the arcs' run (`L ≥ 2π`) change in number — where one is born its contribution grows as a
    // power three halves, which no rule across it settles (the ball screwed tighter than its
    // radius at 0.8492, the bench's at 2.8651) — found among 400 radii, each counted at 400
    // heights, and bisected
    let stretches = |rho: f64| -> usize {
        let Some(s) = span(rho) else { return 0 };
        let (a,b) = (-s,k*theta+s);
        let mut was = false;
        (0..=400).filter(|&i| { let on = run(rho,a+(b-a)*i as f64/400.) >= TAU; let born = on && !was; was = on; born }).count()
    };
    let rhos: Vec<f64> = (0..=400).map(|i| (d+r)*i as f64/400.).collect();
    let counts: Vec<usize> = rhos.iter().map(|&x| stretches(x)).collect();
    let mut cuts = vec![0.,(r-d).abs(),d+r];
    for i in 1..400 {
        if counts[i] == counts[i+1] { continue }
        let (a,b) = cad_kernel::util::roots::bisect(rhos[i],rhos[i+1],|a,b| 0.5*(a+b),|a,b| b-a > 1e-15*(d+r),|m| stretches(m) == counts[i]);
        cuts.push(0.5*(a+b));
    }
    cuts.sort_by(f64::total_cmp);
    cuts.windows(2).map(|w| crate::swept_slid::tamed(w[0],w[1],0.5*tol,&|rho| rho*along(rho))).sum()
}

/// **Where a pipe comes back onto itself, in closed form** (`blend::Pipe::returns`): the ball of
/// radius 1 three out from the axis, screwed 0.2 a radian. Each root carries a point of the start's
/// circle onto another a turn and more on, to rounding: `c(θ₁) = S(t) c(θ₂)`, the two at one
/// distance from the axis and their heights a turn's rise apart once their angles round it are
/// taken off — and there are two (the helices where the turns cross, either side of the circle's
/// middle). A lead longer than the diameter meets nothing.
#[test]
fn a_pipe_comes_back_onto_itself_along_helices() {
    let (r,d) = (1.,3.);
    let pipe = |k: f64| {
        let n = cad_kernel::util::space::unit([0.,d,k]);
        Pipe {carry:Carry::Screw {center:[0.;3],axis:[0.,0.,1.],angle:1.,advance:k},frame:Frame::about([d,0.,0.],n),r}
    };
    let p = pipe(0.2);
    let w = p.spread().unwrap();
    let roots = p.returns([TAU-2.*w-1e-9,2.*TAU],1e-9).unwrap();
    assert_eq!(roots.len(),2,"{roots:?}");
    let s = p.radian().unwrap();
    for [t1,t2,t] in roots {
        let (a,b) = (p.circle(t1).0,s.at(p.circle(t2).0,t));
        assert!(cad_kernel::util::space::distance(a,b) <= 1e-12,"{a:?} against {b:?}");
        assert!((t-TAU).abs() < 2.*w,"a turn on: {t}");
    }
    let w = pipe(0.4).spread().unwrap();
    assert!(pipe(0.4).returns([TAU-2.*w-1e-9,2.*TAU],1e-9).unwrap().is_empty());
}

/// **A ball's pipe that folds is swept by the contact's road** (#880 T1; refused by name as
/// `Folded` before it, #805): a ball reaching past its centre's helix's radius of curvature, `(ρ² +
/// κ²)/ρ`, folds its pipe, which the closed class reads as `Folded` at the ball's centre; under a
/// constant twist that refusal is asked of the contact's road, whose trim keeps of the folded pipe
/// what bounds the sweep. Held within 1e-6 at 1e-6 (2.8e-7 of it; 2.4e-10 at the kernel's
/// tolerance) to the sweep's volume circle by circle, 11.7537013464 (`swept_by_circles`, apart
/// from the kernel, unchanged from 1e-8 to 1e-10; `the_tight_balls_reference_is_its_definition`).
#[test]
fn a_ball_screwed_tighter_than_its_radius_is_swept_by_the_contacts_road() {
    let tool = cad_kernel::build::sphere([0.5,0.,0.],[0.,0.,1.],1.2).unwrap();
    let built = closed(&tool,&screw(2.,0.1),[0.,1.],0.002,1e-6).unwrap_or_else(|e| panic!("{e:?}"));
    assert!((volume(&built)-TIGHT).abs() <= 1e-6*TIGHT,"{} against {TIGHT}",volume(&built));
}

/// **The tight ball at the kernel's tolerance** (#880 T1b): within 1e-9 of its volume circle by
/// circle, 2.4e-10 today — its two faces across the pipe's fold read by columns (`props`), where
/// Green's theorem read them 1.65e-7 and 4e-8 off their own boundaries and the ball 3.3e-9 off.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about ten seconds: the ball at the kernel's tolerance")]
fn the_tight_ball_holds_at_the_kernels_tolerance() {
    let tool = cad_kernel::build::sphere([0.5,0.,0.],[0.,0.,1.],1.2).unwrap();
    let tol = cad_kernel::geom::tolerance(tool.size());
    let built = closed(&tool,&screw(2.,0.1),[0.,1.],0.002,tol).unwrap_or_else(|e| panic!("{e:?}"));
    assert!((volume(&built)-TIGHT).abs() <= 1e-9*TIGHT,"{} against {TIGHT}",volume(&built));
}

/// The volume the ball of radius 1.2 half out from the axis sweeps screwed 0.1 a radian through 2
/// radians (`a_ball_screwed_tighter_than_its_radius_is_swept_by_the_contacts_road`).
const TIGHT: f64 = 11.7537013464;

/// **The tight ball's reference is its definition**, recomputed circle by circle to 1e-9.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about six minutes: the ball's circles to 1e-9")]
fn the_tight_balls_reference_is_its_definition() {
    let v = swept_by_circles(1.2,0.5,0.1,2.,1e-9);
    assert!((v-TIGHT).abs() <= 1e-9,"{v}");
}

/// Two stretches of the pipe the ball of radius 1 three out from the axis sweeps screwed 0.2 a
/// radian, the first over the turns `[0, a]` and the second over `[a, b]`, each a disc screwed
/// (`build::screwed`, as the closed class enters them): each solid and its pipe's surface.
fn stretches(a: f64,b: f64) -> [(cad_kernel::topo::Brep,cad_kernel::geom::Surface);2] {
    use cad_kernel::build::{disc,screwed};
    let (r,d,k) = (1.,3.,0.2);
    let n = cad_kernel::util::space::unit([0.,d,k]);
    let at = |phi: f64| {
        let (s,c) = phi.sin_cos();
        (([d*c,d*s,k*phi]),[-n[1]*s,n[1]*c,n[2]])
    };
    [[0.,a],[a,b]].map(|[from,to]| {
        let (c,m) = at(from);
        let solid = screwed(&disc(c,m,r),[0.;3],[0.,0.,1.],to-from,k*(to-from)).unwrap();
        let sheet = solid.faces().iter().find(|f| f.surface.kind() == "blend").unwrap().surface.clone();
        (solid,sheet)
    })
}

/// **Two stretches of one pipe meet in closed form** (`ssi`'s `pipes_meeting`): abutting at a turn
/// and a half, a turn and a quarter on from where the first starts, they meet round the circle they
/// share and along two helices where the second comes back over the first, every point of each on
/// both surfaces to rounding; read either way round alike. And a plane holding the circle they share
/// meets the first in that circle (`pipe_plane`), which lies in the plane.
#[test]
fn two_stretches_of_one_pipe_meet_round_their_circle_and_along_helices() {
    use cad_kernel::geom::{Curve,Surface};
    use cad_kernel::ssi::{Ssi,intersect};
    let [(_,first),(_,second)] = stretches(0.75*TAU,1.5*TAU);
    let mut shared = None;
    for (a,b) in [(&first,&second),(&second,&first)] {
        let Ssi::Curves(curves) = intersect(a,b,1e-9) else { panic!("not read in closed form") };
        if let Some(Curve::Circle(f,_)) = curves.iter().find(|c| matches!(c,Curve::Circle(..))) { shared = Some(*f) }
        let circles = curves.iter().filter(|c| matches!(c,Curve::Circle(..))).count();
        let helices = curves.iter().filter(|c| c.defined::<cad_kernel::blend::Iso>().is_some()).count();
        assert_eq!((circles,helices),(1,2),"{curves:?}");
        // the circle all on both; each helix a rail of the first read, all on it, and on the
        // second over the stretch of it the second covers too (past that, on its surface extended)
        for c in &curves {
            let iso = c.defined::<cad_kernel::blend::Iso>().is_some();
            let [t0,t1] = if iso { [0.,1.] } else { [0.,TAU] };
            let mut both = 0;
            for i in 0..=64 {
                let p = c.point(t0+(t1-t0)*i as f64/64.);
                assert!(a.implicit(p).abs() <= 1e-9,"off its own: {}",a.implicit(p));
                if b.implicit(p).abs() <= 1e-9 { both += 1 } else { assert!(iso,"the circle off the other: {}",b.implicit(p)) }
            }
            assert!(both >= 8,"{both} of a helix's points on both");
        }
    }
    let f = shared.expect("the circle they share");
    let plane = Surface::Plane(f);
    let Ssi::Curves(cut) = intersect(&first,&plane,1e-9) else { panic!("not read in closed form") };
    assert!(cut.iter().any(|c| matches!(c,Curve::Circle(g,_) if cad_kernel::util::space::distance(g.o,f.o) <= 1e-9)),"{cut:?}");
}

/// **A point past a patch's rim is in none of its face** (`query::Located::face_place`), however near
/// the rim's edge: the failure X5's build met, reduced. Two stretches of one pipe abut round a
/// circle, the second running on smoothly from the first; a point of the second's surface a
/// ten-thousandth past that circle lies on the first's surface extended too, and the first's inverse
/// clamps it onto its end circle — where it was read as in the first's face, so a ray crossing the
/// pipe beside the circle was counted on both stretches and the selected solid placed a point
/// outside it as in. It is out of the first's face and in the second's.
#[test]
fn a_point_past_a_patchs_rim_is_in_none_of_its_face() {
    use cad_kernel::query::{Located,Place};
    let [(first,_),(second,_)] = stretches(0.75*TAU,1.5*TAU);
    let fi = first.faces().iter().position(|f| f.surface.kind() == "blend").unwrap();
    let si = second.faces().iter().position(|f| f.surface.kind() == "blend").unwrap();
    let Some(blend) = second.faces()[si].surface.defined::<cad_kernel::blend::Blend>() else { unreachable!() };
    // the second's points all round, from a hundred-thousandth to a thousandth of a radian of turn
    // on from where it starts, beside the first's end circle
    let span = 0.75*TAU;
    let Some(earlier) = first.faces()[fi].surface.defined::<cad_kernel::blend::Blend>() else { unreachable!() };
    let (a,b) = (Located::new(&first,1e-6),Located::new(&second,1e-6));
    for i in 0..64 {
        for past in [1e-5,1e-4,1e-3] {
            // past the first's end, on the second; and short of the second's start, on the first
            let q = blend.d1([(i as f64+0.5)/64.,past/span]).0;
            assert_eq!(a.face_place(fi,q),Place::Out,"at {q:?}, {past} on");
            assert_eq!(b.face_place(si,q),Place::In,"at {q:?}, {past} on");
            let q = earlier.d1([(i as f64+0.5)/64.,1.-past/span]).0;
            assert_eq!(b.face_place(si,q),Place::Out,"at {q:?}, {past} short");
            assert_eq!(a.face_place(fi,q),Place::In,"at {q:?}, {past} short");
        }
    }
}
