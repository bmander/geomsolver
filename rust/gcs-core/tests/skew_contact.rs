//! **A contact line marched on skew shafts** (#1637): `rates/skew_contact.sv`, a worm against a
//! wheel's flat flanks, and `spiral_bevel/formate_contact.sv`, the pinion of `formate.sv`'s hypoid
//! pair.  Each contact is held to a surface of action — anywhere the gear's flank could be turned
//! to touch — and follows the sliding there as its member sees it, and what comes out is held to
//! the gear's own flank, turned as far as the ratio says: the envelope the member would be cut by.
use gcs_core::envelope::meshing::{seed, Meshing};
use gcs_core::program::Elaborated;
use gcs_core::solid::{MaterialField, Millimetres};
use gcs_core::traced::{lines_at, Need};

use crate::common::parsed::determined;

type V = [f64; 3];

fn index(e: &Elaborated, name: &str) -> usize {
    e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i()
}
fn sub(a: V, b: V) -> V { std::array::from_fn(|k| a[k] - b[k]) }
fn dot(a: V, b: V) -> f64 { (0..3).map(|k| a[k] * b[k]).sum() }
fn cross(a: V, b: V) -> V {
    std::array::from_fn(|k| a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3])
}
fn unit(a: V) -> V { a.map(|x| x / dot(a, a).sqrt()) }

/// A shaft: a point on it and its direction.
#[derive(Clone, Copy)]
struct Shaft(V, V);

impl Shaft {
    /// `x` turned `t` radians about it.
    fn turned(&self, x: V, t: f64) -> V {
        let r = sub(x, self.0);
        let (s, c) = t.sin_cos();
        let (w, along) = (cross(self.1, r), dot(self.1, r));
        std::array::from_fn(|k| self.0[k] + c * r[k] + s * w[k] + (1.0 - c) * along * self.1[k])
    }

    /// How fast a turn about it carries `x`, a radian.
    fn speed(&self, x: V) -> V { cross(self.1, sub(x, self.0)) }
}

/// Two shafts, the first turning a radian while the second turns `ratio`, and the second's flank at
/// rest: how far a point is off it, and its normal there.
struct Pair<F: Fn(V) -> (f64, V)> { first: Shaft, second: Shaft, ratio: f64, flank: F }

impl<F: Fn(V) -> (f64, V)> Pair<F> {
    /// How far `x`, in the fixed frame at `phi` degrees, is from being where the two flanks touch:
    /// off the second's, and how much of the sliding there is not along it, as a part of it.
    fn off(&self, x: V, phi: f64) -> f64 {
        let at = self.ratio * phi.to_radians();
        let (gap, n) = (self.flank)(self.second.turned(x, -at));
        let zero = [0.0; 3];
        let n = sub(self.second.turned(n, at), self.second.turned(zero, at));
        let slide: V = {
            let (a, b) = (self.first.speed(x), self.second.speed(x));
            std::array::from_fn(|k| a[k] - self.ratio * b[k])
        };
        gap.abs().max(dot(unit(slide), n).abs())
    }
}

/// The worm of `skew_contact.sv` and its wheel.
fn worm() -> Pair<impl Fn(V) -> (f64, V)> {
    let (d, lean, tilt) = (20.0, 20f64.to_radians(), (-11f64).to_radians());
    let n = [tilt.cos() * lean.cos(), tilt.cos() * lean.sin(), tilt.sin()];
    Pair { first: Shaft([0.0, 60.0, 0.0], [1.0, 0.0, 0.0]),
           second: Shaft([0.0; 3], [0.0, 0.0, 1.0]), ratio: -2.0 / 40.0,
           flank: move |x| (dot(n, x) - d, n) }
}

const SKEW: &str = include_str!("../../examples/rates/skew_contact.sv");

/// **The worm's contact line is the closed form's at every phase**, on two pieces as on sixteen,
/// and the flank is it as the worm sees it: the wheel's phase, which nothing states, comes out as
/// the ratio's.
#[test]
fn a_worm_touches_a_flat_flank_along_its_closed_form() {
    let e = determined(SKEW);
    let pair = worm();
    for pieces in [2, 16] {
        for (to, phi) in [(-20.0, -20.0), (-20.0, -7.0), (20.0, 7.0), (20.0, 20.0)] {
            for s in [0.0, 2.5, 8.0] {
                let at = |name: &str| lines_at(&e.sketch, index(&e, name), pieces, to, [phi, s],
                                               Need::Point)
                    .unwrap_or_else(|| panic!("no `{name}` at ({phi}, {s})")).x;
                let (x, seen) = (at("contact"), at("flank"));
                let off = pair.off(x, phi);
                assert!(off < 1e-9, "on {pieces} at ({phi}, {s}): {off:.1e}");
                let back = sub(pair.first.turned(x, -f64::to_radians(phi)), seen);
                assert!(dot(back, back).sqrt() < 1e-9, "seen on {pieces} at ({phi}, {s})");
            }
        }
    }
}

/// **`formate.sv`'s pinion from the contact alone**: the flank marched is the one the gear's formed
/// tooth would cut, a cone of the face mill turned with the gear, and at every phase the contact
/// is on that cone square to the sliding.
#[test]
fn a_formate_pinions_flank_is_marched_from_its_contact() {
    let e = fixtures::gear::read(include_str!(
        "../../examples/spiral_bevel/formate_contact.sv"));
    let at = |name: &str| crate::common::at(&e, name);
    let shaft = |a: V, b: V| Shaft(a, unit(sub(b, a)));
    let (apex, mill) = (at("pair.mill.outer_flank.apex"), at("pair.trace.C"));
    let (u, half) = (unit(sub(mill, apex)), 7.5f64.to_radians());
    let pair = Pair {
        first: shaft(at("pair.pinion_cone.A"), at("pair.pinion_cone.foot")),
        second: shaft(at("pair.gear_cone.O"), at("pair.gear_cone.foot")),
        ratio: -0.5,
        flank: move |x| {
            let r = sub(x, apex);
            let z = dot(r, u);
            let across: V = std::array::from_fn(|k| r[k] - z * u[k]);
            let (out, wide) = (unit(across), dot(across, across).sqrt());
            (wide * half.cos() - z * half.sin(),
             std::array::from_fn(|k| out[k] * half.cos() - u[k] * half.sin()))
        },
    };
    let flank = index(&e, "contact.flank");
    for pieces in [8, 32] {
        for (to, phi) in [(-10.0, -10.0), (-10.0, -3.0), (10.0, 3.0), (10.0, 10.0)] {
            for s in [52.0, 53.3, 57.0] {
                let seen = lines_at(&e.sketch, flank, pieces, to, [phi, s], Need::Point)
                    .unwrap_or_else(|| panic!("no flank at ({phi}, {s})")).x;
                let off = pair.off(pair.first.turned(seen, phi.to_radians()), phi);
                // 1e-13 at a node, and between two what the pieces' quintic misses by
                let within = if pieces == 8 { 1e-8 } else { 1e-10 };
                assert!(off < within, "on {pieces} at ({phi}, {s}): {off:.1e}");
            }
        }
    }
}

/// **What a march integrates**: the points the rates move, and what the rows hold by more than
/// would place it. A placed pair of numbers two rows read is placed; three rows on it, one of them
/// reading the moved point too, tie the point through it.
#[test]
fn what_is_held_by_more_than_places_it_is_moved() {
    let rows = |last: usize| vec![(vec![0, 2], 1), (vec![1, 3], 1), (vec![2, 3], last)];
    // three equations over the two numbers beside the moved point's two: both go with it
    assert_eq!(gcs_core::lines::moved(4, &[0, 1], &rows(1)), [0, 1, 2, 3]);
    // each row its own number: both are placed
    assert_eq!(gcs_core::lines::moved(4, &[0, 1], &rows(1)[..2]), [0, 1]);
    // a row over moved points alone places nothing and holds nothing else
    assert_eq!(gcs_core::lines::moved(3, &[0, 1], &[(vec![0, 1], 2), (vec![1, 2], 1)]), [0, 1]);
}

/// The worm's document marched `run` degrees either way, its flank alone, with the wheel's a set and
/// the two meshed `run / 2` either way, then `extra`.
fn meshed(run: f64, extra: &str) -> Elaborated {
    let (from, to) = (SKEW.find("contact := trace").unwrap(), SKEW.find("flank := trace").unwrap());
    let skew = format!("{}{}", &SKEW[..from], &SKEW[to..])
        .replace("(-20deg, 20deg)", &format!("(-{run}deg, {run}deg)"))
        .replacen("use std\n", "use std\nuse std.sets\n", 1);
    determined(&format!("{skew}OF := line(O, F)\nside := std.sets.HalfSpace(O, OF, d: d)\n\
        mesh := meshing(flank, boundary(side) over t in (-{half}deg, {half}deg), \
        under: wheel, seen_from: worm)\n{extra}", half = run / 2.0))
}

/// **The two members touch along a line** (`meshing`): the worm marched from the contact and the
/// wheel's own flank, with nothing lost on the ratio between them.
#[test]
fn the_marched_worm_and_its_wheel_touch_along_a_line() {
    let e = meshed(4.0, "");
    touch_along_a_line(&e, "flank", worm().first, 2.0, 3.0);
}

/// The drawing's one meshing, at `phase` degrees and from the point `s` along the line there, is a
/// line's, with nothing lost on the ratio.  It is started where the march has it: free along the
/// line, a contact started further off slides.
fn touch_along_a_line(e: &Elaborated, flank: &str, member: Shaft, phase: f64, s: f64) {
    let m = Meshing::named(&e.sketch, 0).unwrap();
    let seen = lines_at(&e.sketch, index(e, flank), 32, 4.0, [phase, s], Need::Point).unwrap().x;
    let x = member.turned(seen, phase.to_radians());
    let start = seed(&m, [m.roll; 2], x, phase).unwrap();
    let s = m.at(phase, &start).expect("a contact at every phase");
    assert!(s.line, "a point: {s:?}");
    assert!(s.place.lag.abs() < 1e-6 && s.residual < 1e-9, "{s:?}");
}

/// The hypoid's document marched `run` degrees either way and meshed with the cone of the gear's
/// cutter `run / 2` either way, then `extra`.
fn hypoid_meshed(run: f64, extra: &str) -> Elaborated {
    let text = include_str!("../../examples/spiral_bevel/formate_contact.sv")
        .replace("(-10deg, 10deg)", &format!("(-{run}deg, {run}deg)"));
    fixtures::gear::read(&format!("{text}mesh := meshing(contact.flank, \
        boundary(pair.mill.outer_flank) over t in (-{half}deg, {half}deg), \
        under: pair.gear_turn, seen_from: pair.pinion_turn)\n{extra}", half = run / 2.0))
}

/// **So do the hypoid's pinion and its gear**: the flank marched from the contact, and the cone the
/// gear's flank is formed by.
#[test]
fn the_marched_pinion_and_its_gear_touch_along_a_line() {
    let e = hypoid_meshed(4.0, "");
    let at = |name: &str| crate::common::at(&e, name);
    let (a, b) = (at("pair.pinion_cone.A"), at("pair.pinion_cone.foot"));
    touch_along_a_line(&e, "contact.flank", Shaft(a, unit(sub(b, a))), 2.0, 54.0);
}

/// The same as a document says it, a point held to the contact and the report read.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: solves through the marches' sensitivities")]
fn a_document_meshing_a_marched_flank_reports_line_contact() {
    for e in [meshed(20.0, "Q := point hint((4, 48, 4))\nQ coincident(t == 0deg) mesh\n"),
              hypoid_meshed(10.0, "Q := point hint((54, -1, 0))\nQ coincident(t == 0deg) mesh\n")] {
        let said = gcs_core::report::meshing_text(&e.sketch, 0);
        assert!(said.starts_with("mesh: line contact"), "{said}");
    }
}

/// **And it is the flank of the pinion `formate.sv` builds**, its blank less the gear's tooth swept
/// under the mesh.  A point there reads on that solid, and the solid's boundary is within 1e-9 mm
/// of it: outside on one side of the flank, inside on the other.  What the blank does not reach is
/// no part of the solid, nor what the round of the tooth's tip cuts, `1.25 - 0.3` of the normal
/// module deep and on.
#[test]
fn the_marched_flank_is_the_built_pinions() {
    let e = fixtures::gear::read(include_str!("../../examples/spiral_bevel/formate_contact.sv"));
    let at = |name: &str| crate::common::at(&e, name);
    let body = fixtures::solid(&e, "pair.pinion.body");
    let pinion = Millimetres::<MaterialField>::read(&e.sketch, body, 1e-9).unwrap();
    let (blank, cuts) = Millimetres::static_remainder(&e.sketch, body, 1e-9).unwrap();
    assert_eq!(cuts.len(), 24, "a tooth space swept at each tooth");
    let (a, b) = (at("pair.pinion_cone.A"), at("pair.pinion_cone.foot"));
    let shaft = Shaft(a, unit(sub(b, a)));
    let pitch = at("pair.trace.C");
    let up = unit(sub(at("pair.mill.outer_flank.apex"), pitch));
    let sharp = (1.25 - 0.3) * 2.0 * 25f64.to_radians().cos();
    let (mut read, mut worst) = (0, 0f64);
    for phi in [-9.5, -7.7, -5.9, -4.1, -2.3, -0.5, 1.3, 3.1, 4.9, 6.7, 8.5] {
        for s in [52.05, 53.05, 54.0, 55.0, 55.95, 56.95] {
            let at = |phi: f64, s: f64| lines_at(&e.sketch, index(&e, "contact.flank"), 32,
                                                 10f64.copysign(phi), [phi, s], Need::Point)
                .unwrap_or_else(|| panic!("no flank at ({phi}, {s})")).x;
            let x = at(phi, s);
            let depth = dot(up, sub(shaft.turned(x, phi.to_radians()), pitch));
            if blank.value(x) > -1e-3 || depth > sharp {
                continue;
            }
            let n = unit(cross(sub(at(phi + 0.05, s), at(phi - 0.05, s)),
                               sub(at(phi, s + 0.02), at(phi, s - 0.02))));
            let off = |d: f64| pinion.value(std::array::from_fn(|k| x[k] + d * n[k]));
            assert!(off(1e-9) * off(-1e-9) < 0.0, "at ({phi}, {s}): {:.1e}", off(0.0));
            (read, worst) = (read + 1, worst.max(off(0.0).abs()));
        }
    }
    assert!(read >= 45 && worst < 1e-10, "{read} points, {worst:.1e} mm off at most");
    println!("{read} points, {worst:.1e} mm off at most");
}
