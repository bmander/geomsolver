//! **A round over a rounded body** (#879): a box's four upright edges rounded, then its rims
//! rounded or chamfered round the corners' arcs as one tangent run — the faces a round makes
//! listed to a block by the names the body's boundary has (`round`, `flat`), which faces meet read
//! in the layer the round that asks stands in, and the kernel's meeting of two rounds tangent to
//! one face ending at the point where both touch it; and a plate's top rim rounded past a reflex
//! corner a hair off tangent, its run cut off by the cylinder it leaves (#961 item 2).  Each
//! volume is the closed form's to 1e-9.
use cad_kernel::props;
use std::f64::consts::PI;
use crate::common::rounds::square_run;
use crate::common::close;

/// The stepped plate's outline (#961 item 2), counter-clockwise on the top plane: its thirteen
/// vertices, and each side's arc — its centre and whether it turns clockwise — or none for a line.
/// The side `k3` leaves the lobe arc `k2` (radius 12 about (-12, 0)) at `v3`, `turn` round from the
/// lobe's rightmost point, so the line turns `turn` outward of the circle there: a reflex corner a
/// hair off tangent, the line crossing the circle again `2 · 12 sin turn` back along it.
type Outline = ([[f64; 2]; 13], [Option<([f64; 2], bool)>; 13]);

fn stepped(turn: f64) -> Outline {
    let v = [[-60.0, -4.25], [-26.26315182559591221, -4.25], [-22.06810717100887942, -6.52941176470588225],
             [12.0 * turn.cos() - 12.0, 12.0 * turn.sin()], [0.0, 13.75], [8.0, 21.75], [30.0, 21.75],
             [40.0, 31.75], [40.0, 40.0], [30.0, 50.0], [-60.0, 50.0], [-70.0, 40.0], [-70.0, 5.75]];
    let arc = |c: [f64; 2], cw: bool| Some((c, cw));
    let sides = [None, arc([-26.26315182559591221, -9.25], true), arc([-12.0, 0.0], false), None,
                 arc([8.0, 13.75], true), None, arc([30.0, 31.75], false), None, arc([30.0, 40.0], false),
                 None, arc([-60.0, 40.0], false), None, arc([-60.0, 5.75], false)];
    (v, sides)
}

/// `∫ f` over `[a, b]` by Gauss–Legendre's 16 nodes on each of 48 panels halving toward `a`: at a
/// reflex corner `turn` off tangent the crossing a section's boundary turns at is analytic in the
/// round's angle but for a branch point some `turn` off `a`, which one rule over the whole span
/// converges to only slowly.
fn legendre(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    let nodes = crate::common::rounds::gauss_legendre(16);
    (0..48).map(|j| {
        let (lo, hi) = (a + (b - a) * 0.5f64.powi(j + 1), a + (b - a) * 0.5f64.powi(j));
        let (m, h) = (0.5 * (lo + hi), 0.5 * (hi - lo));
        nodes.iter().map(|&(x, w)| w * h * f(m + h * x)).sum::<f64>()
    }).sum()
}

/// Where the line through `p` along the unit `u` leaves the circle of radius `big` about `c`, `p`
/// within it: how far along.
fn leaving(p: [f64; 2], u: [f64; 2], c: [f64; 2], big: f64) -> f64 {
    let f = [p[0] - c[0], p[1] - c[1]];
    let b = f[0] * u[0] + f[1] * u[1];
    -b + (b * b - (f[0] * f[0] + f[1] * f[1] - big * big)).sqrt()
}

/// **An edge of one operand lying in the other's face is a meeting of the faces it lies in**
/// (`boolean`'s stretches, #961 item 2): the stepped plate's run along `k3` — its round's section
/// swept from `v3` to `v4` — cut off by the lobe's cylinder it leaves `turn` off tangent, what
/// `a_reflex_corner_off_tangent_rounds_its_rim` asks of the kernel. The run's upright edge at `v3`
/// lies in the cylinder; its round face reaches that edge only at its foot, where the two cross at
/// `turn`, and their meeting is traced to that foot, not ended where the march comes within the
/// spread of a touch along the edge. Kept outside the cylinder: the run less what the lobe's disc
/// holds of it, each line of the run's section along `k3` inside the disc to where it leaves it
/// (`leaving`), integrated over the section — to within what the Boolean's tolerance moves its
/// boundary by, its area times the tolerance (the piece reads some 2e-9 of itself low, whatever
/// the turn). Turned `1e-3` to `1e-2`, rounded 1 to 3, mirrored. (Turned `3e-4`, its two crossings
/// 7 µm apart, the cylinder's pieces are refused as not closing, as the plate so turned and
/// rounded 1 was before #961: not held here.)
#[test]
fn a_run_cut_off_by_the_cylinder_it_leaves_off_tangent_is_met_to_its_corner() {
    use cad_kernel::build::{kept_by_solid, prism, Profile, ProfileEdge};
    use cad_kernel::geom::{tolerance, Frame, Surface};
    for (turn, r) in [1e-3, 3e-3, 1e-2].into_iter().flat_map(|t| [(t, 1.0), (t, 2.0), (t, 3.0)]) {
        let (v, _) = stepped(turn);
        let length = (v[4][0] - v[3][0]).hypot(v[4][1] - v[3][1]);
        let u = [(v[4][0] - v[3][0]) / length, (v[4][1] - v[3][1]) / length];
        // into the plate, left of `k3`
        let n = [-u[1], u[0]];
        let (c, big) = ([-12.0, 0.0], 12.0);
        // the section's line `s` in from the side stands `r (1 − sin φ)` high, `s = r (1 − cos φ)`
        let taken = legendre(0.0, PI / 2.0, |phi| {
            let s = r * (1.0 - phi.cos());
            r * (1.0 - phi.sin()) * leaving([v[3][0] + s * n[0], v[3][1] + s * n[1]], u, c, big) * r * phi.sin()
        });
        let want = square_run(r) * length - taken;
        for mirrored in [false, true] {
            let m = |p: [f64; 3]| if mirrored { [-p[0], p[1], p[2]] } else { p };
            let (u3, n3) = (m([u[0], u[1], 0.0]), m([n[0], n[1], 0.0]));
            let corner = m([v[3][0], v[3][1], 10.0]);
            let at = |s: f64, d: f64| [corner[0] + s * n3[0], corner[1] + s * n3[1], 10.0 - d];
            let frame = Frame::new(at(r, r), u3, [-n3[0], -n3[1], 0.0]);
            let angle = |p: [f64; 3]| {
                let d = [p[0] - frame.o[0], p[1] - frame.o[1], p[2] - frame.o[2]];
                let along = |a: [f64; 3]| d[0] * a[0] + d[1] * a[1] + d[2] * a[2];
                along(frame.y).atan2(along(frame.x))
            };
            let (wall, top) = (angle(at(0.0, r)), angle(at(r, 0.0)));
            let edges = vec![ProfileEdge::Line { a: corner, b: at(0.0, r) },
                             ProfileEdge::Arc { frame, r, span: Some([wall.min(top), wall.max(top)]) },
                             ProfileEdge::Line { a: at(r, 0.0), b: corner }];
            let section = Profile { origin: corner, normal: u3, loops: vec![edges], names: Vec::new() };
            let run = prism(&section, 0.0, length).unwrap();
            close(props::volume(&run), square_run(r) * length);
            let lobe = Surface::Cylinder(Frame::new(m([c[0], c[1], 0.0]), [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), big);
            let kept = kept_by_solid(&run, &lobe, false, 0.0)
                .unwrap_or_else(|why| panic!("turn {turn}, r {r}, mirrored {mirrored}: {why}"));
            let tol = tolerance(kept.size());
            kept.check(tol).unwrap();
            let (got, area) = (props::volume(&kept), kept.faces().iter().map(|f| props::area(&kept, f)).sum::<f64>());
            assert!((got - want).abs() <= tol * area, "turn {turn}, r {r}, mirrored {mirrored}: {got} against {want}");
        }
    }
}
