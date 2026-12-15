//! Which exact contact sheets contribute to the fitted faces of the
//! rounded tumbling cube? Run with cargo run --release --example rounded_box_contacts.
//! The grid below checks samples only. It does not certify a global trim.
use cad_kernel::{
    build,
    geom::{tolerance, Surface},
    rounds,
    space::{dot, norm, scale, sub},
    sweeps::{self, RoundedEnvelope, RoundedPoint, RoundedSection},
    trajectory::{Screw, Trajectory},
};

const R: f64 = 0.18;

// Independent check of a recovered contact against the forward equations.
// On a flat or round, recover station from the center of the offset ball.
// The circular arc normal is a normalized blend of two rays of possibly
// unequal length. Compare the sine ratio to that at u=1/2 to cancel the
// unknown lengths (the section spans at most a quarter circle).
fn residual(section: &RoundedSection, q: RoundedPoint) -> f64 {
    let center = |p: RoundedPoint| sub(p.point, scale(p.normal, R));
    let a = section.at([0., 0.]).unwrap();
    let b = section.at([1., 0.]).unwrap();
    let d = sub(center(b), center(a));
    let u = if norm(d) > 1e-12 {
        (dot(sub(center(q), center(a)), d) / dot(d, d)).clamp(0., 1.)
    } else {
        let mid = section.at([0.5, 0.]).unwrap();
        let sine = |p: RoundedPoint, r: RoundedPoint| norm(cad_kernel::space::cross(p.normal, r.normal));
        let (x, y) = (sine(q, a) * sine(mid, b), sine(q, b) * sine(mid, a));
        if x + y == 0. {
            0.
        } else {
            x / (x + y)
        }
    };
    norm(sub(q.point, section.at([u, 0.]).unwrap().point))
}

fn main() {
    let cube = build::block([2.4, -0.6, 1.4], [3.6, 0.6, 2.6]).unwrap();
    let edges = (0..cube.edges().len()).collect::<Vec<_>>();
    let tool = rounds::rounded(&cube, &edges, R, tolerance(cube.size())).unwrap();
    let turn = |origin, axis, ratio| Box::new(Trajectory::Twist(Screw { origin, axis, ratio, advance: 0. }));
    let motion = Trajectory::Relative {
        source: turn([2., 0., 0.], [0., 0., 1.], 0.25),
        observer: turn([0., 0.5, 0.5], [1., 0., 0.], 1.),
    };
    let a = 75_f64.to_radians();
    let envelope = RoundedEnvelope::new(&tool, &motion, [-a, a], 1e-5).unwrap();
    let body = sweeps::sweep(&tool, &motion, [-a, a], 0.006).unwrap().built().unwrap();
    println!("face,flat,round,corner,endpoint,unresolved,max_fit_distance,max_section_residual");
    for (index, face) in body.faces().iter().enumerate() {
        if !matches!(face.surface, Surface::BSpline(..)) {
            continue;
        }
        let mut count = [0; 5];
        let (mut fit, mut check) = (0_f64, 0_f64);
        for i in 0..32 {
            for j in 0..32 {
                let p = face.surface.point([i, j].map(|k| (k as f64 + 0.5) / 32.));
                let Some(q) = envelope.contact_near(p) else {
                    count[4] += 1;
                    continue;
                };
                fit = fit.max(norm(sub(p, q.point)));
                if q.time.abs() == a {
                    count[3] += 1;
                    continue;
                }
                let kind = match tool.faces()[q.face].surface {
                    Surface::Plane(..) => 0,
                    Surface::Cylinder(..) => 1,
                    Surface::Sphere(..) => 2,
                    _ => unreachable!(),
                };
                count[kind] += 1;
                let sections = envelope.sections(q.time).unwrap();
                let err = sections
                    .iter()
                    .filter(|s| s.face() == q.face)
                    .map(|s| residual(s, q))
                    .fold(f64::INFINITY, f64::min);
                check = check.max(err);
            }
        }
        let [flat, round, corner, end, unresolved] = count;
        println!("{index},{flat},{round},{corner},{end},{unresolved},{fit:.6e},{check:.6e}");
    }
}
