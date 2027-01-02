//! A helical rack's tooth under its roll (`swept::extruded::screwed`): the sheet its section's
//! envelope makes, over the tooth counts and depths a gear is made in; and how far up its flank a
//! rack's sheet is laid, whatever the blank it cuts.

use cad_kernel::build::Seg;
use cad_kernel::geom::{Curve,Frame};
use cad_kernel::swept::extruded::{screwed, sheet, Screwed};
use cad_kernel::swept::planar_cut::PlanarStep;
use cad_kernel::swept::sheet::Say;
use std::f64::consts::PI;

type V = [f64; 3];

/// The rack: normal module `mn` (mm), pressure angle 20°, leaned `beta` about the radius, its tooth
/// `hf` past the pitch line with both tip corners rounded `r`, against `teeth` teeth of tip `ha`; `off` (radians) how far each round's
/// ends stand past its touches, as a solved drawing's do by the solve's rounding.
struct Rack { teeth: usize, mn: f64, beta: f64, ha: f64, hf: f64, r: f64, off: f64 }

impl Rack {
    fn pitch(&self) -> f64 { self.teeth as f64 * self.mn / (2. * self.beta.cos()) }

    /// The tooth in its normal plane, `(out along the radius, across)`, walked counter-clockwise:
    /// tip, round, flank, back, flank, round.
    fn profile(&self) -> (Frame, Vec<Seg>) {
        let (sn, cs) = self.beta.sin_cos();
        let frame = Frame { o: [0.; 3], x: [1., 0., 0.], y: [0., cs, sn], z: [0., -sn, cs] };
        let alpha = 20f64.to_radians();
        let (rp, hw) = (self.pitch(), PI * self.mn / 4.);
        let (tip, back) = (rp - self.hf, rp + 2. * self.mn);
        let across = |x: f64| hw + (x - rp) * alpha.tan();
        // the round's centre, `r` inside the tip and the flank, and its touch on each
        let cx = tip + self.r;
        let cy = across(cx) - self.r / alpha.cos();
        let touch = [cx - self.r * alpha.sin(), cy + self.r * alpha.cos()];
        let at = |p: [f64; 2]| -> V { frame.at([p[0], p[1], 0.]) };
        let line = |a: [f64; 2], b: [f64; 2]| {
            let (a, b) = (at(a), at(b));
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            Seg { curve: Curve::Line { p: a, d: d.map(|x| x / l) }, t: [0., l], source: 0 }
        };
        let arc = |c: [f64; 2], from: f64, to: f64| Seg {
            curve: Curve::Circle(Frame { o: at(c), ..frame }, self.r), t: [from, to], source: 0 };
        let flank = PI / 2. + alpha;
        (frame, vec![
            line([tip, cy], [tip, -cy]),
            arc([cx, -cy], PI, 2. * PI - flank + self.off),
            line([touch[0], -touch[1]], [back, -across(back)]),
            line([back, -across(back)], [back, across(back)]),
            line([back, across(back)], touch),
            arc([cx, cy], flank + self.off, PI),
        ])
    }
}

/// **A round's end is no piece of the envelope** (#904 C9): where a rack's tip round runs smoothly
/// into its flank, the cut leaves the one for the other at a single roll, and the corner between
/// them has no fan.  Its touch is solved to a rounding, so each side's roll there differs
/// from the other's by some 1e-11 of a degree, either way round; halved to be fitted, that stretch never kept to a curve
/// it was all rounding of, and one gear in a few was refused as needing more than 8192 spans.
#[test]
fn a_rounded_racks_envelope_takes_no_span_at_its_rounds_ends() {
    let say = Say { stage: &|_| {}, mark: &|_| {} };
    let mut refused = Vec::new();
    let mut most = 0;
    for teeth in 17..=40 {
        for (hf, off) in [(1., 1e-12), (1., -1e-12), (1.25, 1e-12), (1.25, -1e-12)] {
            let mn = 1.5;
            let rack = Rack { teeth, mn, beta: 15f64.to_radians(), ha: mn, hf: hf * mn, r: 0.25 * mn, off };
            let (normal, walk) = rack.profile();
            let program = [PlanarStep::Slide { direction: [0., 1.], advance: 2. * PI * rack.pitch() },
                PlanarStep::Turn { centre: [0., 0.], ratio: 1. }, PlanarStep::Relative];
            let world = Frame { o: [0.; 3], x: [1., 0., 0.], y: [0., 1., 0.], z: [0., 0., 1.] };
            let read = Screwed::read(&[walk], normal.z, [-15., 15.], world, &program).expect("a rack's screw");
            let tip = rack.pitch() + rack.ha;
            let near = |p: V| (p[0].hypot(p[1]) - tip).max(p[2].abs() - 5.);
            match screwed("space", &read, [-60., 60.], &near, None, &|_, _| Default::default(), &say) {
                Ok(fitted) => { assert!(fitted.error < 1.125e-4); most = most.max(fitted.sheet.rows) }
                Err(why) => refused.push(format!("{teeth} teeth, {hf} deep, {off:e} off: {}", why.message)),
            }
        }
    }
    assert!(refused.is_empty(), "{} of 96 refused:\n{}", refused.len(), refused.join("\n"));
    assert!(most < 100, "a curve of {most} rows");
}

/// **A flank is laid as far as the blank reaches, however thin the blank is there** (#699).  A rack
/// whose flank is two lines, 20° to radius 21 and 5° beyond, cuts a disc of radius 20 with a thin
/// hoop standing off its rim, which only the outer line reaches.  Which of the profile's pieces cut
/// the blank was asked at nine heights along the prism, so a hoop between two of them was not seen,
/// the outer line was left off the sheet, and the solid kept its hoop whole, without a word.
#[test]
fn a_rack_cuts_a_hoop_thinner_than_any_spacing_of_its_heights() {
    let say = Say { stage: &|_| {}, mark: &|_| {} };
    let world = Frame { o: [0.; 3], x: [1., 0., 0.], y: [0., 1., 0.], z: [0., 0., 1.] };
    let corners: [V; 6] = [[18., -0.842856, 0.], [18., 0.842856, 0.], [21., 1.934766, 0.], [24., 2.197232, 0.],
        [24., -2.197232, 0.], [21., -1.934766, 0.]];
    // walked counter-clockwise: from the tip back along the lower flank
    let walk: Vec<Seg> = (0..6).map(|k| {
        let (a, b) = (corners[(7 - k) % 6], corners[(6 - k) % 6]);
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        Seg { curve: Curve::Line { p: a, d: [(b[0] - a[0]) / l, (b[1] - a[1]) / l, 0.] }, t: [0., l], source: k }
    }).collect();
    // convex but where the flank turns out, at radius 21
    let convex: Vec<bool> = (0..6).map(|k| {
        let (Curve::Line { d: p, .. }, Curve::Line { d: q, .. }) = (&walk[k].curve, &walk[(k + 1) % 6].curve) else { unreachable!() };
        p[0] * q[1] - p[1] * q[0] > 0.
    }).collect();
    let program = [PlanarStep::Slide { direction: [0., 1.], advance: 40. * PI }, PlanarStep::Turn { centre: [0.; 2], ratio: 1. },
        PlanarStep::Relative];
    // how far from the axis the sheet runs, its profile's prism over heights -8 to 2
    let laid = |near: &(dyn Fn(V) -> f64 + Sync)| -> f64 {
        let fitted = sheet("space", std::slice::from_ref(&walk), std::slice::from_ref(&convex), [-8., 2.], world, &program,
            [-60., 60.], near, None, &[], &|_, _| Default::default(), &say).unwrap_or_else(|why| panic!("{}", why.message));
        fitted.sheet.points.iter().map(|p| p[0].hypot(p[1])).fold(0., f64::max)
    };
    let disc = |p: V| (p[0].hypot(p[1]) - 20.).max((p[2] + 3.).abs() - 3.);
    // the disc alone is cut by the inner lines, and the outer are proven clear of it
    let alone = laid(&disc);
    assert!(alone < 21.4, "the disc's sheet runs to {alone}");
    for thick in [0.2, 0.02, 0.002] {
        for at in [-5.3, -2.15, -1.75, -0.6] {
            let hoop = |p: V| { let r = p[0].hypot(p[1]); (r - 21.6).max(21.4 - r).max((p[2] - at).abs() - thick / 2.) };
            let reach = laid(&|p| disc(p).min(hoop(p)));
            assert!(reach > 21.6, "a hoop {thick} mm thick at height {at} is met by a sheet that runs to {reach}");
        }
    }
}
