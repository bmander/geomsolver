//! **What `std.shapes`' polygons name** (#1375): a `Hex` its corners, its edges and its closed
//! outline, a `Polygon` corners and edges that a `face` closes whatever their count.  Each makes a
//! solid of its closed-form volume, read one level deep (no W204), and costs the drawing no
//! unknown and no row over the one vertex and one turn a `ring` solves for.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::{drift, Code};

use crate::common::{at_path, close, parsed::prog_of, text::solved};
use crate::shell::exact_volume;

/// A shape `h` about the origin of `std.top`, a bore beside it, then `rest`.
fn drawn(shape: &str, rest: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids\nuse std.shapes\nin std.top {{\n  \
             o := point\n  fix((0, 0)) o\n  x := point\n  fix((10, 0)) x\n  ref := line(o, x)\n  \
             bore := radius(3mm) circle(center: o)\n  h := std.shapes.{shape}\n}}\n{rest}")
}

/// A prism 5 thick, `name`, of `section`.
fn prism(name: &str, section: &str) -> String {
    format!("{name} := solid(std.solids.Prism({section}, from: 0mm, to: 5mm))\n")
}

fn deep(src: &str) -> Vec<String> {
    drift(&prog_of(src)).iter().filter(|d| d.code == Code::W204)
        .map(|d| d.span.slice(src).to_string()).collect()
}

/// The outline as it stands, in a face with a hole, and drawn again through the corners and the
/// edges: `√3/2 · af²` over the thickness, at each way the hexagon may be turned.
#[test]
fn a_hexagon_makes_a_nut_by_the_names_it_gives() {
    let area = 3f64.sqrt() / 2.0 * 100.0;
    for phase in [0, 30, 90, 200] {
        let src = drawn(&format!("Hex(o, ref, af: 10mm, phase: {phase}deg)"), &[
            prism("blank", "h.loop"), prism("nut", "face(h.loop, holes: bore)"),
            prism("edged", "face(h.e)"),
            prism("cornered", "face(h.v[0], h.v[1], h.v[2], h.v[3], h.v[4], h.v[5], -> close)"),
            "claim h.e[1] distance(10mm) h.e[4]\n".into(),
        ].concat());
        assert_eq!(deep(&src), [""; 0]);
        let e = solved(&src);
        for name in ["blank", "edged", "cornered"] {
            close(exact_volume(&e, name), area * 5.0);
        }
        close(exact_volume(&e, "nut"), (area - 9.0 * std::f64::consts::PI) * 5.0);
        // `v[k]` a corner `af / √3` out, at `phase` and `k` sixths of a turn from `ref`
        for k in 0..6 {
            let at = |n: &str| e.sketch.world_point(at_path(&e, n).i());
            let (p, o, x) = (at(&format!("h.v[{k}]")), at("o"), at("x"));
            let turn = f64::to_radians(phase as f64 + 60.0 * k as f64);
            let (d, r): (Vec<f64>, Vec<f64>) = (0..3).map(|i| (p[i] - o[i], x[i] - o[i])).unzip();
            let along = d.iter().zip(&r).map(|(a, b)| a * b).sum::<f64>() / 10.0;
            close(d.iter().map(|a| a * a).sum::<f64>(), 100.0 / 3.0);
            assert!((along - 10.0 / 3f64.sqrt() * turn.cos()).abs() < 1e-9, "v[{k}] at {phase}");
        }
    }
}

/// A `Polygon` of any count closes as the `face` of its edges: `n/2 · r² sin(360°/n)`.
#[test]
fn a_polygon_of_any_count_closes_as_the_face_of_its_edges() {
    for n in [3, 4, 7, 12] {
        let src = drawn(&format!("Polygon(o, ref, n: {n}, r: 10mm, phase: 0deg)"),
                        &prism("blank", "face(h.e)"));
        assert_eq!(deep(&src), [""; 0]);
        let area = n as f64 / 2.0 * 100.0 * (std::f64::consts::TAU / n as f64).sin();
        close(exact_volume(&solved(&src), "blank"), area * 5.0);
    }
}

/// A `Hex` is what a `Polygon` of six is: as many unknowns, none free, no row redundant — read or
/// not, its outline states nothing.
#[test]
fn a_hexagon_costs_what_a_polygon_of_six_does() {
    let ledger = |shape: &str, rest: &str| {
        let mut sk = solved(&drawn(shape, rest)).sketch;
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        (d.n_params, d.n_equations, d.dof, d.n_redundant)
    };
    let six = ledger("Polygon(o, ref, n: 6, r: 10mm / sqrt(3), phase: 0deg)", "");
    assert_eq!((six.2, six.3), (0, 0));
    for rest in [String::new(), prism("blank", "h.loop")] {
        assert_eq!(ledger("Hex(o, ref, af: 10mm, phase: 0deg)", &rest), six);
    }
}
