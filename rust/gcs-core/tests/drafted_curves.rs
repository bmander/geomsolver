//! **A drafted prism of a curve closing with no corner** (`build::drafted`, issue #1065's item 10,
//! NIST CTC-02's side pads): an ellipse, or a spline round on itself, swept along its normal with
//! its section at ordinate `h` the curve's parallel `|h| tan θ` into its material. The side is the
//! ruled face between its end sections, each the curve's exact parallel (`Curve::Parallel`), so
//! the solid is the draft itself: a convex curve of area `A` and perimeter `P` moved in by `d` (less
//! than its least radius of curvature) bounds `A − P d + π d²` and is `P − 2π d` round (Steiner),
//! and each side's slant is `√(1 + tan² θ)`. Held to those to 1e-9: one side of the parting plane
//! and across it, drafted in and out, the ellipse given as itself and as its rational spline, and
//! the pad united with the plate it stands on.
use gcs_core::brep::boolean::{combined,Op};
use gcs_core::brep::build::{drafted,Profile,ProfileEdge};
use gcs_core::brep::geom::{tolerance,Curve,Frame};
use gcs_core::brep::props::volume;
use gcs_core::brep::topo::Brep;
use std::f64::consts::{PI,TAU};

use crate::brep::{block,total_area};

const A: f64 = 10.;
const B: f64 = 6.;

/// The ellipse's perimeter, by the trapezoid rule round it (a smooth periodic integrand, exact to
/// rounding long before 4096 points).
fn perimeter() -> f64 {
    let n = 4096;
    (0..n).map(|k| { let t = TAU*k as f64/n as f64; (A*A*t.sin().powi(2)+B*B*t.cos().powi(2)).sqrt() }).sum::<f64>()*TAU/n as f64
}

/// The ellipse `x²/A² + y²/B² = 1` on `z = 0`, as itself or as its rational spline.
fn ellipse(as_spline: bool) -> Profile {
    let frame = Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]);
    let edge = if as_spline {
        let unit = gcs_core::brep::nurbs::arc(&Frame::WORLD,1.,[0.,TAU]);
        let poles = unit.poles.iter().map(|q| [A*q[0],B*q[1],0.]).collect();
        ProfileEdge::Spline(std::sync::Arc::new(gcs_core::brep::nurbs::BSpline {poles,..unit}))
    } else {
        ProfileEdge::Exact(Curve::Ellipse(frame,A,B))
    };
    Profile {origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![edge]],names:vec![vec!["pad".into()]]}
}

/// The drafted ellipse's volume and area from ordinate `h0` to `h1`, drafted `theta`: each side of
/// the parting plane `∫ A(h τ) dh` and its side `√(1 + τ²) ∫ P(h τ) dh`, its caps the sections at
/// its ends.
fn closed_form(h0: f64,h1: f64,theta: f64) -> (f64,f64) {
    let (tau,p) = (theta.tan(),perimeter());
    let section = |d: f64| PI*A*B-p*d+PI*d*d;
    // ∫₀ᴴ A(hτ) dh and ∫₀ᴴ P(hτ) dh, H ≥ 0
    let vol = |h: f64| PI*A*B*h-p*tau*h*h/2.+PI*tau*tau*h.powi(3)/3.;
    let side = |h: f64| (1.+tau*tau).sqrt()*(p*h-PI*tau*h*h);
    let (a,b) = (h0.abs(),h1.abs());
    let (v,s) = if h0 < 0. && h1 > 0. { (vol(a)+vol(b),side(a)+side(b)) } else { ((vol(b)-vol(a)).abs(),(side(b)-side(a)).abs()) };
    (v,s+section(a*tau)+section(b*tau))
}

fn close(what: &str,got: f64,want: f64) {
    assert!((got-want).abs() <= 1e-9*want.abs(),"{what}: {got} against {want} ({:e})",(got-want)/want);
}

/// `drafted` of the ellipse, valid, against its closed form.
fn holds(as_spline: bool,h0: f64,h1: f64,degrees: f64) -> Brep {
    let p = ellipse(as_spline);
    let theta = degrees.to_radians();
    let b = drafted(&p,h0,h1,theta).unwrap_or_else(|e| panic!("{e}"));
    b.check(tolerance(b.size())).unwrap_or_else(|e| panic!("{e}"));
    let (v,a) = closed_form(h0,h1,theta);
    close("volume",volume(&b),v);
    close("area",total_area(&b),a);
    b
}

/// **The pad**: an ellipse 20 by 12 run 35 along its normal, drafted 3° — its section shrinking as
/// it rises — and as the ellipse's own rational spline, the same solid; and drafted out.
#[test]
fn a_drafted_ellipse_is_its_parallels_ruled() {
    let b = holds(false,0.,35.,3.);
    assert_eq!(b.faces.len(),3);
    assert_eq!(b.faces.iter().map(|f| f.surface.kind()).filter(|&k| k == "plane").count(),2);
    holds(true,0.,35.,3.);
    holds(false,0.,35.,-3.);
}

/// **Across the parting plane**: each side drafted away from it, two pieces glued at the ellipse
/// they share.
#[test]
fn a_drafted_ellipse_across_its_parting_plane_is_two_pieces() {
    let b = holds(false,-10.,25.,5.);
    assert_eq!(b.faces.len(),4);
}

/// **A draft past the curve's sharpest bend** — an ellipse 20 by 12 moved in past `B²/A = 3.6` at
/// the ends of its long axis — is refused, saying so.
#[test]
fn a_draft_past_the_curves_bend_is_refused() {
    let why = drafted(&ellipse(false),0.,35.,10f64.to_radians()).unwrap_err();
    assert!(why.contains("sharpest bend"),"{why}");
}

/// **The pad on its wall**: united with the plate it stands on, the plate and the pad's volumes.
#[test]
fn a_drafted_ellipse_united_with_its_wall() {
    let pad = holds(false,0.,35.,3.);
    let plate = block([-20.,-15.,-8.],[20.,15.,0.]);
    let joined = combined(&plate,&pad,Op::Union,0.).unwrap_or_else(|e| panic!("{e}"));
    joined.check(tolerance(joined.size())).unwrap_or_else(|e| panic!("{e}"));
    close("the plate and pad's volume",volume(&joined),40.*30.*8.+closed_form(0.,35.,3f64.to_radians()).0);
}
