//! **The cubic B-spline basis** (#721 F2c), which is `cad-util`'s (`cad_util::cubic`), and the fit
//! of a sampled stretch, which reads a `nurbs::BSpline` and so is the kernel's.
pub use crate::util::cubic::*;

/// A planar stretch read by `sweep` (`n` chords over `[lo, hi]`, `lo < hi`) over `(a, b)`
/// (decreasing where the stretch runs against the parameter) as a cubic B-spline within `tol`,
/// its ends put exactly at `ends` where given: its poles, knots and the error measured.
pub fn fit_sampled(sweep: &dyn Fn(f64,f64,usize) -> Vec<(f64,f64)>,(a,b): (f64,f64),ends: Option<((f64,f64),(f64,f64))>,tol: f64)
    -> Option<(Vec<(f64,f64)>,Vec<f64>,f64)> {
    fit_held(sweep,(a,b),ends,tol,tol)
}

/// The most spans a fit is doubled to for the sake of `held` alone (`fit_held`): past it the fit
/// in hand within `tol` stands.
pub const HELD_SPANS: usize = 512;

/// The same stretch **held within `held` where its fit closes in, and never further off than
/// `tol`** (`held <= tol`): the samples are doubled until the fit stands within `held`, and the
/// nearest fit met stands where it does not — where a doubling no longer brings the fit four
/// times nearer (a cubic through a smooth curve comes sixteen times nearer; one that does not is
/// at the curve's own roughness, which more poles would only follow) or the spans pass
/// `HELD_SPANS` — so long as it is within `tol`.  `None` as `fit_sampled`'s: no fit within `tol`.
pub fn fit_held(sweep: &dyn Fn(f64,f64,usize) -> Vec<(f64,f64)>,(a,b): (f64,f64),ends: Option<((f64,f64),(f64,f64))>,
    held: f64,tol: f64) -> Option<(Vec<(f64,f64)>,Vec<f64>,f64)> {
    use crate::nurbs::BSpline;
    let (lo,hi) = (a.min(b),a.max(b));
    let mut n = 8;
    // the nearest fit met within `tol`, and the error of the fit before this one
    let mut nearest: Option<(Vec<(f64,f64)>,Vec<f64>,f64)> = None;
    let mut before = f64::INFINITY;
    loop {
        let mut fine = sweep(lo,hi,2*n);
        if a > b { fine.reverse(); }
        let mut through: Vec<(f64,f64)> = fine.iter().step_by(2).copied().collect();
        let last = through.len()-1;
        if let Some(ends) = ends {
            (through[0],through[last]) = ends;
        }
        let fractions = (0..=n).map(|k| k as f64/n as f64).collect();
        let (ctrl,knots,t) = interpolating_ctrl_at(&through,fractions)?;
        let s = BSpline::new(DEGREE,knots.clone(),ctrl.iter().map(|&(x,y)| [x,y,0.]).collect()).ok()?;
        // each halfway sample's distance to the fit, from the fit's own halfway parameter
        let err = (0..n).map(|k| {
            let q = [fine[2*k+1].0,fine[2*k+1].1,0.];
            let mut u = (t[k]+t[k+1])/2.;
            for _ in 0..8 {
                let (x,d,dd) = s.d2(u);
                let e = crate::util::space::sub(x,q);
                let h = crate::util::space::dot(d,d)+crate::util::space::dot(e,dd);
                if !(h > 0.) { break }
                u = (u-crate::util::space::dot(e,d)/h).clamp(t[k],t[k+1]);
            }
            crate::util::space::distance(s.point(u),q)
        }).fold(0.,f64::max);
        if err <= held { return Some((ctrl,knots,err)) }
        let closing = err <= before/4.;
        before = err;
        if err <= tol && nearest.as_ref().is_none_or(|f| err < f.2) {
            nearest = Some((ctrl,knots,err));
        }
        n *= 2;
        if nearest.is_some() && (!closing || n > HELD_SPANS) { return nearest }
        if n > 2048 { return nearest }
    }
}
