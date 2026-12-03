//! **What makes an exact swept cut quick, and reads as the long way did**: a spline's foot found
//! from its spans' Bézier forms, a field's side of a level read without the operands it does not
//! need, a cone's step read where the pair meets, a prism of whole circles turned as its section,
//! and a closed instance's swept gear built once for every copy of it.

use cad_kernel::geom::{Curve, Frame, Surface};
use cad_kernel::nurbs::{arc, interpolate, BSpline};
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{distance as dist, dot, sub};
use std::f64::consts::{FRAC_PI_4, TAU};
use std::sync::Arc;

type V = [f64; 3];

/// The curve's nearest point to `p` by a walk over a thousand samples a span refined by Newton:
/// what the foot is held to, written apart from it.
fn walked(b: &BSpline, p: V) -> f64 {
    let [a, z] = b.domain();
    let mut best = (f64::INFINITY, a);
    for j in 0..=20_000 {
        let t = a + (z - a) * j as f64 / 20_000.;
        let d = dist(b.point(t), p);
        if d < best.0 { best = (d, t); }
    }
    let mut t = best.1;
    for _ in 0..50 {
        let (x, d, dd) = b.d2(t);
        let e = sub(x, p);
        let (g, h) = (dot(e, d), dot(d, d) + dot(e, dd));
        if !(h > 0.) { break }
        t = (t - g / h).clamp(a, z);
    }
    dist(b.point(t), p)
}

/// **A spline's foot is the nearest point of it** (`BSpline::nearest`): its spans' samples read
/// off their Bézier forms find the point a dense walk finds, on a wavy cubic and on a rational
/// circle, from points near the curve, on it and far off it; asked again, a thread's held foot is
/// the same answer to the bit.
#[test]
fn a_splines_foot_is_the_nearest_point_of_it() {
    let pts: Vec<V> = (0..12).map(|i| {
        let x = i as f64;
        [x, (0.9 * x).sin() * 3., 0.2 * x * x - x]
    }).collect();
    let ts: Vec<f64> = (0..12).map(|i| i as f64 / 11.).collect();
    let wavy = interpolate(&pts, &ts, 3).unwrap();
    let circle = arc(&Frame::new([1., -2., 0.5], [0., 0., 1.], [1., 0., 0.]), 4., [0., TAU]);
    let mut rng = Rng::new(0x5eed);
    for b in [wavy, circle] {
        let curve = Curve::BSpline(Arc::new(b.clone()));
        let [a, z] = b.domain();
        for k in 0..60 {
            let on = b.point(a + (z - a) * rng.uniform(0., 1.));
            let off = match k % 3 { 0 => 0., 1 => 0.3, _ => 6. };
            let p = [on[0] + off * rng.uniform(-1., 1.), on[1] + off * rng.uniform(-1., 1.), on[2] + off * rng.uniform(-1., 1.)];
            let t = curve.inverse(p);
            let found = dist(b.point(t), p);
            let want = walked(&b, p);
            assert!(found <= want + 1e-9 * (1. + want), "the foot of {p:?} is {found} away, a walk finds {want}");
            assert_eq!(curve.inverse(p).to_bits(), t.to_bits(), "asked again");
        }
    }
}

/// **A cone's step is read where the pair meets** (`Surface::feature_within`): a cone framed at
/// its apex says nothing of its curvature by its radius there, and a box far from its axis reads
/// the least radius of curvature in it, `ρ / cos α`, never more than a point of the box has.
#[test]
fn a_cones_feature_is_read_in_the_box_it_is_asked_over() {
    let cone = Surface::Cone(Frame::about([0.; 3], [0., 0., 1.]), 0., FRAC_PI_4);
    assert!(cone.feature() < 1e-300);
    let (lo, hi) = ([9., -1., 4.], [11., 1., 6.]);
    let f = cone.feature_within(lo, hi);
    let half = dist(lo, hi) / 2.;
    assert!((f - (10. - half) / FRAC_PI_4.cos()).abs() < 1e-12, "{f}");
    // no point of the box is nearer the axis than the bound read
    let mut rng = Rng::new(7);
    for _ in 0..200 {
        let p: V = std::array::from_fn(|k| rng.uniform(lo[k], hi[k]));
        assert!(p[0].hypot(p[1]) / FRAC_PI_4.cos() >= f);
    }
    // a box about the axis reads the cone as its frame does
    assert_eq!(cone.feature_within([-1., -1., 0.], [1., 1., 1.]), cone.feature());
}

/// **A plane across a swept sheet meets it in its curve carried there** (`ssi::intersect`): a
/// sheet one linear span across, its second row its first moved along a line, as a generating
/// sweep's sheet is, cut by a plane the line crosses — the curve carried along the line onto the
/// plane, its poles the sheet's, not a trace fitted through hundreds; nothing past the sheet's ends,
/// and a plane leaving it through its sides traced as before.
#[test]
fn a_plane_across_a_swept_sheet_meets_it_in_its_curve_carried_there() {
    use cad_kernel::nurbs::Net;
    use cad_kernel::ssi::{intersect, Ssi};
    let pts: Vec<V> = (0..9).map(|i| { let x = i as f64; [x, (0.7 * x).sin() * 2., 0.] }).collect();
    let ts: Vec<f64> = (0..9).map(|i| i as f64 / 8.).collect();
    let curve = interpolate(&pts, &ts, 3).unwrap();
    let rise = [0.3, -0.2, 5.];
    let net = Net { du: 3, dv: 1, uknots: curve.knots.clone(), vknots: vec![0., 0., 1., 1.],
        poles: curve.poles.iter().map(|&p| vec![p, [p[0] + rise[0], p[1] + rise[1], p[2] + rise[2]]]).collect(), weights: None };
    let sheet = Surface::BSpline(Frame::about([0.; 3], [0., 0., 1.]), Arc::new(net.clone()));
    let up = cad_kernel::util::space::unit(rise);
    let at = |h: f64| Surface::Plane(Frame::about([0., 0., h], up));
    let Ssi::Curves(found) = intersect(&at(2.), &sheet, 1e-9) else { panic!("traced") };
    let [Curve::BSpline(c)] = &found[..] else { panic!("{found:?}") };
    assert_eq!(c.poles.len(), curve.poles.len());
    for k in 0..=40 {
        let u = k as f64 / 40.;
        // on the plane, and on the sheet: the first row's point carried along the line
        let q = c.point(u);
        let level = dot(up, [0., 0., 2.]);
        let s = (level - dot(up, curve.point(u))) / dot(up, rise);
        assert!((dot(up, q) - level).abs() < 1e-12 && dist(q, net.point(u, s)) < 1e-12, "{u}");
    }
    assert!(matches!(intersect(&sheet, &at(9.), 1e-9), Ssi::Curves(v) if v.is_empty()));
    // a plane through the sheet's middle steeply, leaving it through its sides
    let leaning = Surface::Plane(Frame::about([4., 0., 2.], [1., 0., 0.4]));
    assert!(matches!(intersect(&leaning, &sheet, 1e-9), Ssi::Traced));
}
