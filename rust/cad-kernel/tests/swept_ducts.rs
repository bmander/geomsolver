//! **A twisted duct turned about a line beside it** (#243): a tool whose walls have no closed form,
//! so where a sheet meets one is read by its foot's walk, rounding and all, and whose contact folds
//! at a point that no sample need stand on.  Gated by a sum that shares no code with the kernel
//! (`turned_duct`).
use cad_kernel::blend::Blend;
use cad_kernel::build::carried;
use cad_kernel::geom::{Carry, DefinedSurface, Surface};
use cad_kernel::props::volume;
use cad_kernel::swept::closed::closed;
use cad_kernel::topo::{Brep, Pcurve};
use cad_kernel::trajectory::{Screw, Trajectory};

/// The kernel's bar and tolerance the sweeps here are built to.
const BAR: f64 = 1e-3;
const TOL: f64 = 1e-6;

/// **The volume of the duct's sweep, layer by layer**: the axle stands square to every plane `z`, and
/// a circle of radius `r` about it there meets the duct in arcs, their ends the roots of the
/// section's own inequality along it.  The turn lengthens each arc by its angle, and arcs that then
/// overlap are one.  Summed `r` times their length over `r` by an adaptive Gauss–Kronrod rule (the
/// length jumps where the circle grazes the duct), and over `z` by Gauss's.
fn turned_duct(twist: f64, turn: f64, from: f64, axle: f64) -> f64 {
    const LAYERS: usize = 60;
    const STEPS: usize = 300;
    let (twist, turn) = (twist.to_radians(), turn.to_radians());
    // outside the twisted square at `y` by this much, on the circle's side toward the duct
    let g = |y: f64, r: f64, z: f64| -> f64 {
        let x = axle - (r * r - y * y).max(0.).sqrt();
        let (s, c) = (twist * (y - from) / 40.).sin_cos();
        (x * c + z * s).abs().max((z * c - x * s).abs()) - 10.
    };
    let arcs = |r: f64, z: f64| -> f64 {
        let (lo, hi) = (from.max(-r), (from + 40.).min(r));
        if hi <= lo { return 0. }
        let ys: Vec<f64> = (0..=STEPS).map(|k| lo + (hi - lo) * k as f64 / STEPS as f64).collect();
        let f: Vec<f64> = ys.iter().map(|&y| g(y, r, z)).collect();
        let root = |mut a: f64, mut b: f64| {
            let within = g(a, r, z) <= 0.;
            for _ in 0..44 { let m = 0.5 * (a + b); if (g(m, r, z) <= 0.) == within { a = m } else { b = m } }
            0.5 * (a + b)
        };
        let mut ends: Vec<f64> = Vec::new();
        if f[0] <= 0. { ends.push(lo) }
        for k in 0..STEPS {
            if (f[k] <= 0.) != (f[k + 1] <= 0.) { ends.push(root(ys[k], ys[k + 1])); continue }
            // a turning point whose crossing no step sees: the circle grazing the duct
            if k + 2 > STEPS || (f[k + 1] <= 0.) != (f[k + 2] <= 0.) { continue }
            let sign = if f[k + 1] > 0. { 1. } else { -1. };
            if sign * f[k + 1] > sign * f[k] || sign * f[k + 1] > sign * f[k + 2] || f[k + 1].abs() > 0.2 { continue }
            let (mut a, mut b) = (ys[k], ys[k + 2]);
            for _ in 0..60 {
                let (c, d) = (a + (b - a) / 3., b - (b - a) / 3.);
                if sign * g(c, r, z) < sign * g(d, r, z) { b = d } else { a = c }
            }
            let m = 0.5 * (a + b);
            if (g(m, r, z) <= 0.) != (f[k + 1] <= 0.) { ends.extend([root(ys[k], m), root(ys[k + 2], m)]) }
        }
        if f[STEPS] <= 0. { ends.push(hi) }
        ends.sort_by(f64::total_cmp);
        let (mut sum, mut done) = (0., f64::NEG_INFINITY);
        for e in ends.chunks_exact(2) {
            let (a, b) = ((e[0] / r).clamp(-1., 1.).asin().max(done), (e[1] / r).clamp(-1., 1.).asin() + turn);
            if b > a { sum += b - a }
            done = done.max(b);
        }
        r * sum
    };
    // Kronrod's fifteen points and weights, and Gauss's seven among them
    const X: [f64; 8] = [0.991455371120812639, 0.949107912342758525, 0.864864423359769073, 0.741531185599394440,
        0.586087235467691130, 0.405845151377397167, 0.207784955007898468, 0.];
    const K: [f64; 8] = [0.022935322010529225, 0.063092092629978553, 0.104790010322250184, 0.140653259715525919,
        0.169004726639267903, 0.190350578064785410, 0.204432940075298892, 0.209482141084727828];
    const G: [f64; 4] = [0.129484966168869693, 0.279705391489276668, 0.381830050505118945, 0.417959183673469388];
    let over_r = |a: f64, b: f64, z: f64| -> f64 {
        let (mut open, mut sum) = (vec![(a, b, 1e-3, 0)], 0.);
        while let Some((a, b, tol, depth)) = open.pop() {
            let (c, h) = (0.5 * (a + b), 0.5 * (b - a));
            let (mut fine, mut coarse) = (0., 0.);
            for i in 0..8 {
                let v = if i == 7 { arcs(c, z) } else { arcs(c - h * X[i], z) + arcs(c + h * X[i], z) };
                fine += h * K[i] * v;
                if i % 2 == 1 { coarse += h * G[i / 2] * v }
            }
            if (fine - coarse).abs() < tol || depth > 40 { sum += fine; continue }
            open.extend([(a, c, tol / 1.5, depth + 1), (c, b, tol / 1.5, depth + 1)]);
        }
        sum
    };
    // the radii the duct lies within: its middle on the line x = 0, its corners 10√2 off it
    let reach = 200f64.sqrt();
    let far = from.abs().max((from + 40.).abs());
    let near = if from <= 0. && from + 40. >= 0. { 0. } else { from.abs().min((from + 40.).abs()) };
    let (r0, r1) = ((axle - reach).hypot(near), (axle + reach).hypot(far));
    // the layers parted at the flat ends' own faces, z = ±10
    let bands = [(-reach, -10., LAYERS / 4), (-10., 10., LAYERS), (10., reach, LAYERS / 4)];
    bands.iter().map(|&(a, b, n)| {
        let h = (b - a) / n as f64;
        (0..n).flat_map(|k| [(-0.6f64.sqrt(), 5.), (0., 8.), (0.6f64.sqrt(), 5.)].map(|(x, w)| (k, x, w))).map(|(k, x, w)| {
            let z = a + h * (k as f64 + 0.5 + 0.5 * x);
            let area: f64 = (0..24).map(|p| {
                let at = |p: usize| r0 + (r1 - r0) * p as f64 / 24.;
                over_r(at(p), at(p + 1), z)
            }).sum();
            w / 18. * h * area
        }).sum::<f64>()
    }).sum()
}

/// `duct` with each wall one line carried, as the solver draws it: `carried` turns the section it ends
/// on back to where it began, and its wall runs from one line to another a rounding apart.
fn of_one_line(duct: Brep) -> Brep {
    let mut ed = duct.clone().edit();
    for (i, f) in duct.faces().iter().enumerate() {
        let mut f = f.clone();
        let Surface::Defined(frame, d) = &f.surface else { continue };
        let w = d.of::<Blend>().unwrap();
        f.surface = Surface::Defined(*frame, DefinedSurface::new(Blend::of(w.a.clone(), w.ta, w.a.clone(), w.ta, w.carry, false)));
        let s = f.surface.clone();
        for c in f.loops.iter_mut().flatten() {
            let e = &duct.edges()[c.edge.index()];
            let [a, b] = e.t.map(|t| s.inverse(e.point(t, duct.vertices())));
            c.pcurve = Pcurve::Inverse { a, b };
        }
        ed.set_face(cad_kernel::FaceId::new(i), f);
    }
    ed.finish()
}

/// The volume of the sweep of a 20 mm square duct along `y` from `from` to `from + 40`, turning
/// `twist` degrees about its own middle as it runs, turned `turn` degrees about the line `x = axle`
/// along `z`: built, its walls each `one_line` or not, and its boundary checked.
fn built(twist: f64, turn: f64, from: f64, axle: f64, one_line: bool) -> f64 {
    let square = crate::swept_rings::polygon(&[[-10., from, -10.], [-10., from, 10.], [10., from, 10.], [10., from, -10.]]);
    let along = Carry::Screw { center: [0., from, 0.], axis: [0., 1., 0.], angle: twist.to_radians(), advance: 40. };
    let duct = carried(&square, along).unwrap();
    let duct = if one_line { of_one_line(duct) } else { duct };
    assert!((volume(&duct) - 16000.).abs() < 1e-3, "the duct holds {}", volume(&duct));
    let about = Trajectory::Twist(Screw { origin: [axle, 0., 0.], axis: [0., 0., 1.], ratio: 1., advance: 0. });
    let b = closed(&duct, &about, [0., turn.to_radians()], BAR, TOL).unwrap_or_else(|e| panic!("{e:?}"));
    b.check(TOL).unwrap_or_else(|k| panic!("{k:?}"));
    volume(&b)
}

/// The sum is the closed form of the duct that does not twist: each circle about the axle meets it
/// in one arc, so `20 (800 + α (R² − ρ²) / 2)` with `R` its farthest corner and `ρ` its nearest edge.
#[test]
fn the_sum_is_an_untwisted_ducts_closed_form() {
    let closed = 20. * (800. + 20f64.to_radians() * (70f64.powi(2) + 40f64.powi(2) - 50f64.powi(2)) / 2.);
    let sum = turned_duct(0., 20., 0., 60.);
    assert!((sum - closed).abs() < 0.1, "{sum} against {closed}");
}

/// Its exact build against the sum.
fn agrees(twist: f64, turn: f64, from: f64, axle: f64, one_line: bool) {
    let (built, sum) = (built(twist, turn, from, axle, one_line), turned_duct(twist, turn, from, axle));
    assert!((built - sum).abs() < 1., "{built} against {sum}");
}

/// **A sheet's meeting with a twisted wall at the roll's end reaches the sheet's own edge**
/// (`contacts::pose_meeting`): its last root, on the rim, was refused as a jump, `h` there being the
/// rounding of the wall's foot; the meeting stopped 7e-5 mm short, in the middle of the wall, and
/// nothing was cut along it.  Held on walls of one line, where the foot's rounding falls so.
#[test]
fn a_twisted_duct_turned_off_its_end_is_built() { agrees(30., 40., -10., 60., true) }

/// **Every fold of a contact is a cut** (`contacts::folded`): of the three folds this duct's contact
/// has, two stood evenly between two samples, a step across them under the tolerance, and were not
/// seen, so one sheet ran through its own cusp.  And **an edge's sheet reads its meeting on its own
/// side of the rim** (`pose_meeting`): read across it, past the end of the wall, the meeting that
/// leaves by the middle of the duct's edge began 3e-4 mm off it, where the rounding had it so — with
/// the duct drawn square to the axes, and not when all of it was turned by a thousandth.
#[test]
fn a_duct_whose_contact_folds_between_two_samples_is_built() { agrees(90., 40., -10., 60., false) }

/// The same with the axle in the plane of the duct's end, as a duct is most often drawn.
#[test]
fn a_twisted_duct_turned_about_a_line_in_its_ends_plane_is_built() { agrees(30., 40., 0., 60., false) }

/// **What an instant holds inside the tool is off the boundary, however near a sheet it lies** (the
/// trim's `buried`): the duct's wall at the roll's start runs 0.04 mm past its contact under the
/// contact's sheet, 6e-5 deep, less than the hair membership is read to either side, and was kept
/// beside the sheet over it.
#[test]
fn a_strip_of_wall_thinner_under_its_sheet_than_a_hair_is_dropped() { agrees(90., 40., 0., 60., true) }
