//! What the kernel's tests share: a volume held to its closed form (`close`, `near`), a lens of two
//! discs and an adaptive quadrature worked out here, never asked of the kernel — and, beside them,
//! `rounds`, the closed forms rounds are held to; `bench`, brep-bench's swept cases the swept
//! tests read; `step`, a STEP file written by hand; and `bar`, a prism tool by its half-spaces.
#![allow(dead_code)]

pub mod bar;
pub mod bench;
pub mod rounds;
pub mod step;
use cad_kernel::util::space::norm;

/// `got` within 1e-9 of `want`, relative: a volume against its closed form.
pub fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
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
