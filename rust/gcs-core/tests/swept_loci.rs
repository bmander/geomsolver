//! **Loci in a patch's domain, and a sheet meeting itself** (#780 L1, docs/swept-solid-design.md
//! §3 and step 6, `brep::swept::closed`): a ball screwed through more than a turn at a lead short
//! of its diameter sweeps a pipe that comes back onto itself (X5). Entered stretch by stretch, each
//! meeting itself nowhere, the pipe's stretches meet pairwise in closed form — along the helices of
//! the points of its circle the screw carries onto one another a turn on (`blend::Pipe::returns`),
//! and round the circle where two abut — and the arrangement and membership do the rest. Held to a
//! volume worked apart from the build in the screw's helical coordinates, to a Monte Carlo of the
//! sweep's definition, and to membership.
use gcs_core::brep::props::volume;
use gcs_core::brep::swept::closed::closed;
use gcs_core::brep::trajectory::{Screw,Trajectory};
use std::f64::consts::{PI,TAU};

/// The screw about the world's `z` turning `theta` and rising `k` a radian over the roll `[0, 1]`.
fn screw(theta: f64,k: f64) -> Trajectory {
    Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:theta,advance:TAU*k*theta})
}

/// `∫ f` over `[a, b]` by Gauss–Legendre's eight points (`integral::GAUSS8`) on each of `n` pieces,
/// each read at `a + (b − a)(1 − cos τ)/2` so that a square-root end is smooth in `τ`.
fn integral(a: f64,b: f64,n: usize,f: &dyn Fn(f64) -> f64) -> f64 {
    if !(b > a) { return 0. }
    let g = |t: f64| { let (s,c) = t.sin_cos(); f(0.5*(a+b)-0.5*(b-a)*c)*0.5*(b-a)*s };
    (0..n).map(|i| {
        let (lo,hi) = (PI*i as f64/n as f64,PI*(i+1) as f64/n as f64);
        let (m,h) = (0.5*(lo+hi),0.5*(hi-lo));
        gcs_core::integral::GAUSS8.iter().map(|&(x,w)| w*h*g(m+h*x)).sum::<f64>()
    }).sum()
}

/// Where a concave `f` is most over `[a, b]`, and how much (`roots::brent` on `−f`, its ends read
/// too).
fn most(a: f64,b: f64,f: &dyn Fn(f64) -> f64) -> (f64,f64) {
    let least = gcs_core::roots::brent(&|x| -f(x),a,b,1e-14*(1.+a.abs().max(b.abs())),200,|_,_| false);
    [(least.at,-least.value),(a,f(a)),(b,f(b))].into_iter().fold((a,f64::NEG_INFINITY),|m,x| if x.1 > m.1 { x } else { m })
}

/// Where `f` changes sign between each two of `n + 1` points evenly over each of `pieces`, settled
/// within that bracket (`roots::bracketed_root`).
fn sign_changes(pieces: &[f64],n: usize,f: &dyn Fn(f64) -> f64) -> Vec<f64> {
    let mut out = Vec::new();
    for w in pieces.windows(2) {
        let xs: Vec<f64> = (0..=n).map(|i| w[0]+(w[1]-w[0])*i as f64/n as f64).collect();
        let fs: Vec<f64> = xs.iter().map(|&x| f(x)).collect();
        for i in 0..n {
            if fs[i]*fs[i+1] < 0. { out.push(gcs_core::roots::bracketed_root(|x| Some(f(x)),xs[i],fs[i],xs[i+1],fs[i+1],1e-14*(1.+xs[i].abs()))) }
        }
    }
    out
}

/// **The volume a ball of radius `r` about `(d, 0, 0)` sweeps screwed about the world's `z` through
/// `theta` radians, rising `k` a radian** (`k > 0`), worked apart from the kernel in the screw's
/// helical coordinates. A point at `(ρ, ψ, z)` is swept where the ball holds it screwed back by
/// some `φ` in `[0, θ]`: where the ball's slice by the cylinder of radius `ρ`, `B_ρ` in `(ψ_b, z_b)`
/// (`ρ² + d² − 2ρd cos ψ_b + z_b² ≤ r²`, convex), holds `(ψ − φ, z − kφ)` up to whole turns of `ψ`.
/// So at each `(ρ, z)` the angles swept are `z/k + σ` for `σ = ψ_b − z_b/k` over the points of `B_ρ`
/// with `z_b` in `[z − kθ, z]` — one interval, the image of a convex set — and round the circle they
/// cover `min(2π, σ_max − σ_min)`: the pipe meeting itself is where that reaches `2π`. `σ_max` is
/// the most of the concave `φ_ρ(z_b) − z_b/k` over the strip (`φ_ρ` the slice's half-width, `acos((ρ²
/// + d² + z_b² − r²)/2ρd)`), `σ_min` the least of `−φ_ρ − z_b/k`. The volume is `∫ ρ ∫ min(2π, L) dz
/// dρ`: in `z` cut where the strip's ends cross the slice's top and bottom, where each extreme's
/// inner point enters and leaves the strip, and where `L` crosses `2π`; in `ρ` where the slice's
/// height is the climb and where `L` first reaches `2π` up a slice; each piece read by `integral`.
fn swept_volume(r: f64,d: f64,k: f64,theta: f64) -> f64 {
    let rise = k*theta;
    // (the angles a circle's slice covers are at most its own and the roll's: short of a turn
    // together, they never cover it, and `L` has no `2π` to cross)
    let returns = theta+2.*(r/d).asin() >= TAU;
    // at the radius `ρ`: the slice's half-height, and `L` at the height `z` (`span`, uncapped)
    let slice = |rho: f64| {
        let h = (r*r-(rho-d)*(rho-d)).max(0.).sqrt();
        let half = move |zb: f64| ((rho*rho+d*d+zb*zb-r*r)/(2.*rho*d)).clamp(-1.,1.).acos();
        let span = move |z: f64| -> f64 {
            let (lo,hi) = ((z-rise).max(-h),z.min(h));
            if !(hi > lo) { return 0. }
            most(lo,hi,&|zb| half(zb)-zb/k).1+most(lo,hi,&|zb| half(zb)+zb/k).1
        };
        (h,half,span)
    };
    let at_rho = |rho: f64| -> f64 {
        let (h,half,span) = slice(rho);
        if !(h > 0.) { return 0. }
        // each extreme's inner point over the whole slice
        let (iu,il) = (most(-h,h,&|zb| half(zb)-zb/k).0,most(-h,h,&|zb| half(zb)+zb/k).0);
        let mut cuts = vec![-h,h,-h+rise,h+rise,iu,iu+rise,il,il+rise];
        cuts.retain(|&z| z >= -h && z <= h+rise);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x,y| (*x-*y).abs() <= 1e-13);
        // and where `L` crosses `2π`
        if returns { let more = sign_changes(&cuts,64,&|z| span(z)-TAU); cuts.extend(more); cuts.sort_by(f64::total_cmp) }
        cuts.windows(2).map(|w| integral(w[0],w[1],8,&|z| span(z).min(TAU))).sum::<f64>()*rho
    };
    let (lo,hi) = (d-r,d+r);
    let mut cuts = vec![lo,hi];
    if rise < 2.*r { let off = (r*r-0.25*rise*rise).sqrt(); cuts.extend([d-off,d+off]) }
    if returns {
        // the most `L` reaches up the slice, less `2π`: sampled, and polished
        let reaches = |rho: f64| -> f64 {
            let (h,_,span) = slice(rho);
            let step = (2.*h+rise)/200.;
            let best = (0..=200).map(|i| -h+step*i as f64).max_by(|x,y| span(*x).total_cmp(&span(*y))).unwrap_or(0.);
            most(best-step,best+step,&span).1-TAU
        };
        cuts.extend(sign_changes(&[lo,hi],400,&reaches));
    }
    cuts.sort_by(f64::total_cmp);
    cuts.windows(2).map(|w| integral(w[0],w[1],32,&at_rho)).sum()
}

/// **The sweep's definition sampled**: whether the ball of radius `r` about `(d, 0, 0)`, screwed
/// back by some roll of the screw (`φ` radians about `z`, `k φ` along it, over `[0, θ]`), holds `p` —
/// the roll read at a step of a two-hundredth of the ball's angle at the axis, only where the helix
/// through `p` is within the ball's heights — apart from `swept::member`.
fn screwed_ball_holds(p: [f64;3],r: f64,d: f64,k: f64,theta: f64) -> bool {
    let rho = p[0].hypot(p[1]);
    if (rho-d).abs() > r { return false }
    let psi = p[1].atan2(p[0]);
    let step = (r/d).asin()/200.;
    // the rolls bringing `p` level with the ball: `z − kφ` within `[−r, r]`
    let (lo,hi) = (((p[2]-r)/k).max(0.),((p[2]+r)/k).min(theta));
    if hi < lo { return false }
    let n = ((hi-lo)/step).ceil() as usize+1;
    (0..=n).any(|i| {
        let phi = lo+(hi-lo)*i as f64/n as f64;
        let (s,c) = (psi-phi).sin_cos();
        let z = p[2]-k*phi;
        (rho*c-d).hypot(rho*s).hypot(z) <= r
    })
}

/// **A ball screwed through more than a turn at a lead short of its diameter comes back onto its own
/// pipe, and closes into its sweep** (#780 L1's X5 case): a ball of radius 1 three out from the
/// axis, screwed a turn and a half at 0.2 a radian (a lead of 1.26 against a diameter of 2), and
/// two and a half turns at 0.12 (where a point of the circle meets the helices of two others, a turn
/// and two turns on). Before L1 the pipe, entered whole, crossed itself and the judge refused the
/// build (`Unbuilt::Wrong`). Each is held to its volume worked apart (`swept_volume`) — and that
/// volume is short of the pipe's own by what the turns share, so the case is the pipe meeting
/// itself — to a Monte Carlo of the definition within four standard errors, and to membership.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 70 s: two balls screwed past a turn, each built, judged and sampled")]
fn a_ball_screwed_past_a_turn_meets_its_own_pipe_and_closes_into_its_sweep() {
    let (r,d) = (1.,3.);
    for (k,turns) in [(0.2,1.5),(0.12,2.5)] {
        let theta = turns*TAU;
        let tool = gcs_core::brep::build::sphere([d,0.,0.],[0.,0.,1.],r).unwrap();
        let path = screw(theta,k);
        let built = closed(&tool,&path,[0.,1.],0.002,1e-6).unwrap_or_else(|e| panic!("{turns} turns at {k}: {e:?}"));
        let expected = swept_volume(r,d,k,theta);
        // the pipe as though it met itself nowhere (Weyl's tube and the ball), which it does
        let unmet = 4./3.*PI*r*r*r+PI*r*r*theta*(d*d+k*k).sqrt();
        assert!(expected < unmet-0.5,"{turns} turns at {k}: the turns share nothing ({expected} against {unmet})");
        assert!((volume(&built)-expected).abs() <= 1e-9*expected,"{turns} turns at {k}: {} against {expected}",volume(&built));
        let (lo,hi) = built.bounds();
        let (sampled,error) = crate::swept_closed::monte_carlo(lo,hi,20000,31,&|p| screwed_ball_holds(p,r,d,k,theta));
        assert!((sampled-expected).abs() <= 4.*error,"{turns} turns at {k}: sampled {sampled} ± {error} against {expected}");
        crate::swept_closed::agrees(&built,&tool,&path);
    }
}

/// **The worked volume is the pipe's where the pipe meets itself nowhere**: below a turn,
/// `swept_volume` is Weyl's tube and the ball, `4/3 π r³ + π r² θ √(d² + k²)`, which the closed class
/// already builds (`swept_closed::a_ball_screwed_closes_into_the_pipe_about_its_centres_helix`) —
/// the reference held to a closed form before it is held to a build.
#[test]
fn the_worked_volume_of_a_ball_screwed_short_of_a_turn_is_weyls_tube() {
    let (r,d,k,theta): (f64,f64,f64,f64) = (1.,3.,0.2,1.5);
    let weyl = 4./3.*PI*r*r*r+PI*r*r*theta*(d*d+k*k).sqrt();
    let worked = swept_volume(r,d,k,theta);
    assert!((worked-weyl).abs() <= 1e-10*weyl,"{worked} against {weyl}");
}
