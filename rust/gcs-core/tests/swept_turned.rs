//! What the solver's suite reads beside **a round face about an axis leaning to a turn's** (#780
//! C3, `brep::turned`, `brep::swept::closed`): the volume a leaning drum turned whole sweeps, of
//! its slices' radial spans worked apart from the build, which the solid sweeps' examples hold a
//! document's sweep to. The turned surface's own tests are the kernel's
//! (`cad-kernel/tests/swept_turned.rs`, #1077).
use crate::brep::simpson;
use gcs_core::space::{add,cross,dot,scale,sub,unit};
use std::f64::consts::{PI,TAU};

type V = [f64;3];

/// The slice at height `z` of the cylinder of radius 1 about the axis through `(5, 1.2, 0)` along
/// `a` (`a_y = 0`): the ellipse `E(φ) = m + (cos φ / cos β) s + sin φ w` about the axis's point `m`
/// at the height (`s` the axis's shadow, `w` across it), and the angles where `ρ²` along it is least
/// or most — the roots of its rate, closed form in `φ`, bracketed between 3600 samples and settled
/// (`roots::bracketed_root`).
fn slice_ellipse(a: V,z: f64) -> (impl Fn(f64) -> V,Vec<f64>) {
    let ca = a[2];
    let m = add([5.,1.2,0.],scale(a,z/ca));
    let (s,w) = (unit([a[0],a[1],0.]),[-a[1]/a[0].hypot(a[1]),a[0]/a[0].hypot(a[1]),0.]);
    let e = move |phi: f64| add(m,add(scale(s,phi.cos()/ca),scale(w,phi.sin())));
    let rate = |phi: f64| { let p = e(phi); let d = add(scale(s,-phi.sin()/ca),scale(w,phi.cos())); 2.*(p[0]*d[0]+p[1]*d[1]) };
    let n = 3600;
    let critical = (0..n).filter_map(|k| {
        let (p0,p1) = (k as f64*TAU/n as f64,(k+1) as f64*TAU/n as f64);
        let (f0,f1) = (rate(p0),rate(p1));
        (f0*f1 <= 0. && f0 != f1).then(|| gcs_core::roots::bracketed_root(|x| Some(rate(x)),p0,f0,p1,f1,1e-15))
    }).collect();
    (e,critical)
}

/// The radii squared the level slice at height `z` of `flat_drum` (leaning along `a` in the plane
/// `y = 1.2`, `a_y = 0`) spans about the world's `z`, in closed form apart from any build. The
/// slice of its side's cylinder is the ellipse `E(φ) = m + (cos φ / cos β) s + sin φ w` about its
/// axis's point `m` at the height (`s` the axis's shadow, `w` across it), whose points stand at
/// `t = z / cos β + tan β cos φ` along the axis: the slice is the ellipse's region where `|t| ≤ 1.5`,
/// arcs where `cos φ` lies between the ends' values, closed by chords along the end planes. `ρ²` is
/// convex, so it is greatest on an arc (where its rate round the ellipse is nought, found by
/// Newton from 3600 samples) or at a corner (`cos φ` an end's value), and least there or at a
/// chord's foot.
fn flat_drum_spans(a: V,z: f64) -> (f64,f64) {
    let (ca,ta) = (a[2],a[0]/a[2]);
    let (e,critical) = slice_ellipse(a,z);
    let r2 = |phi: f64| { let p = e(phi); p[0]*p[0]+p[1]*p[1] };
    // the ellipse's points within the ends: `cos φ` within `[lo, hi]`
    let (lo,hi) = ((-1.5-z/ca)/ta,(1.5-z/ca)/ta);
    let held = |phi: f64| { let c = phi.cos(); c >= lo-1e-15 && c <= hi+1e-15 };
    // the arcs' critical points
    let mut values: Vec<f64> = critical.into_iter().filter(|&phi| held(phi)).map(r2).collect();
    // the corners, and each chord's foot where it falls between its corners
    for c in [lo,hi] {
        if !(c > -1. && c < 1.) { continue }
        let phi = c.acos();
        let (p,q) = (e(phi),e(-phi));
        values.extend([r2(phi),r2(-phi)]);
        let d = sub(q,p);
        let f = -(p[0]*d[0]+p[1]*d[1])/(d[0]*d[0]+d[1]*d[1]);
        if f > 0. && f < 1. { let x = add(p,scale(d,f)); values.push(x[0]*x[0]+x[1]*x[1]) }
    }
    let near = values.iter().copied().fold(f64::INFINITY,f64::min);
    let far = values.iter().copied().fold(f64::NEG_INFINITY,f64::max);
    (near,far)
}

/// **The volume `flat_drum` sweeps turned whole about the world's `z`, worked apart from any
/// build**: `∫ π (ρ_max² − ρ_min²) dz` over its level slices, each convex and clear of the axis, its
/// radii in closed form (`flat_drum_spans`). The integrand is cut where its form changes — the
/// drum's lowest and highest points and where each rim begins and ends to cut the slices
/// (`±1.5 cos β ± sin β`), and where each rim's points are where the side's contact reaches it (the
/// rim's points whose side normal is square to the turn's velocity, found by bisection), where the
/// farthest or nearest point of a slice passes from its side onto its corner — and each piece read
/// by Simpson's rule under `z = z₀ + (z₁ − z₀)(1 − cos πs)/2`, which takes the square-root growth at
/// a slice's first and last height out of the integrand.
pub(crate) fn flat_drum_whole(a: V) -> f64 {
    let o = [5.,1.2,0.];
    let up = unit(sub([0.,0.,1.],scale(a,a[2])));
    let (e1,e2) = (unit(cross(a,[0.,1.,0.])),[0.,1.,0.]);
    let mut cuts = vec![];
    for side in [1.,-1.] {
        let c = add(o,scale(a,1.5*side));
        cuts.extend([c[2]-up[2],c[2]+up[2]]);
        // the rim's points where the side's normal is square to the turn's velocity
        let g = |phi: f64| { let n = add(scale(e1,phi.cos()),scale(e2,phi.sin())); dot(n,cross([0.,0.,1.],add(c,n))) };
        let at = |phi: f64| add(c,add(scale(e1,phi.cos()),scale(e2,phi.sin())))[2];
        for k in 0..720 {
            let (lo,hi) = (k as f64*TAU/720.,(k+1) as f64*TAU/720.);
            let (glo,ghi) = (g(lo),g(hi));
            if glo*ghi > 0. || glo == ghi { continue }
            cuts.push(at(gcs_core::roots::bracketed_root(|x| Some(g(x)),lo,glo,hi,ghi,1e-15)));
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.windows(2).map(|q| {
        let (z0,z1) = (q[0],q[1]);
        simpson(0.,1.,400,|s| {
            let z = z0+(z1-z0)*0.5*(1.-(PI*s).cos());
            let dz = (z1-z0)*0.5*PI*(PI*s).sin();
            if dz == 0. { return 0. }
            let (n,f) = flat_drum_spans(a,z);
            PI*(f-n)*dz
        })
    }).sum()
}
