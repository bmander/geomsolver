//! What the kernel's tests share: a volume held to its closed form (`close`, `near`), a lens of two
//! discs and an adaptive quadrature worked out here, never asked of the kernel, and two solids
//! touching held to the Booleans that add them up (`touching`) — and, beside them,
//! `rounds`, the closed forms rounds are held to; `bench`, brep-bench's swept cases the swept
//! tests read; `step`, a STEP file written by hand; and `bar`, a prism tool by its half-spaces.
#![allow(dead_code)]

pub mod bar;
pub mod bench;
pub mod rounds;
pub mod step;
use cad_kernel::boolean::{combined,Op};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::norm;

/// `got` within 1e-9 of `want`, relative: a volume against its closed form.
pub fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
}

/// `got` within 1e-9 of `want`, relative, as `close`, said as `what`.
pub fn close_as(what: &str,got: f64,want: f64) {
    assert!((got-want).abs() <= 1e-9*want.abs(),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

/// The unit vector along `a`.
pub fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = norm(a);
    [a[0] / l, a[1] / l, a[2] / l]
}

/// `volume` against `expected`, within `bar` of it.
pub fn near(volume: f64,expected: f64,bar: f64) {
    eprintln!("volume {volume:.9} against {expected:.9}");
    assert!((volume-expected).abs() <= bar*expected,"{volume} against {expected}");
}

/// Of two discs of radii `a` and `b`, centres `d` apart, the lens they share.
pub fn lens(a: f64, b: f64, d: f64) -> f64 {
    let half = |a: f64, b: f64| ((d * d + a * a - b * b) / (2.0 * d * a)).acos();
    a * a * half(a, b) + b * b * half(b, a)
        - 0.5 * ((-d + a + b) * (d + a - b) * (d - a + b) * (d + a + b)).sqrt()
}

/// `∫ f` over `[a, b]` by adaptive Simpson's rule, to `tol`.
pub fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, tol: f64) -> f64 {
    fn step(f: &dyn Fn(f64) -> f64, a: f64, b: f64, fa: f64, fm: f64, fb: f64, whole: f64, tol: f64, depth: u32) -> f64 {
        let m = 0.5 * (a + b);
        let (lm, rm) = (f(0.5 * (a + m)), f(0.5 * (m + b)));
        let (left, right) = ((m - a) / 6.0 * (fa + 4.0 * lm + fm), (b - m) / 6.0 * (fm + 4.0 * rm + fb));
        if depth == 0 || (left + right - whole).abs() <= 15.0 * tol {
            return left + right + (left + right - whole) / 15.0;
        }
        step(f, a, m, fa, lm, fm, left, tol / 2.0, depth - 1) + step(f, m, b, fm, rm, fb, right, tol / 2.0, depth - 1)
    }
    let (fa, fm, fb) = (f(a), f(0.5 * (a + b)), f(b));
    step(f, a, b, fa, fm, fb, (b - a) / 6.0 * (fa + 4.0 * fm + fb), tol, 48)
}

/// The union of `a` and `b`, which touch at a point or along a line alone: valid, the two whole.
pub fn united(a: &Brep,b: &Brep,what: &str) {
    let union = combined(a,b,Op::Union,0.).unwrap_or_else(|m| panic!("{what}, union: {m}"));
    union.check(1e-8).unwrap_or_else(|m| panic!("{what}, union: {m}"));
    let (v,want) = (volume(&union),volume(a)+volume(b));
    assert!((v-want).abs() <= 1e-12*want,"{what}, union: {v} against {want}");
}

/// `a` cut by `b`, which touches it alone: valid, `a` whole within `bar` of its volume.
pub fn cut_whole(a: &Brep,b: &Brep,what: &str,bar: f64) {
    let cut = combined(a,b,Op::Cut,0.).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
    cut.check(1e-8).unwrap_or_else(|m| panic!("{what}, cut: {m}"));
    let va = volume(a);
    assert!((volume(&cut)-va).abs() <= bar*va,"{what}, cut: {} against {va}",volume(&cut));
}

/// Every Boolean of `a` and `b`, touching at a point alone, either way round: valid, the union both
/// whole, the cut the first whole, the common part empty or refused as nothing (never a solid).
pub fn touching(a: &Brep,b: &Brep,what: &str) {
    for (x,y) in [(a,b),(b,a)] {
        united(x,y,what);
        cut_whole(x,y,what,1e-12);
        if let Ok(common) = combined(x,y,Op::Common,0.) {
            let vx = volume(x);
            assert!(volume(&common).abs() <= 1e-12*vx,"{what}, common: {}",volume(&common));
        }
    }
}
