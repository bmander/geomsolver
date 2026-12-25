//! **A round or a chamfer on a body built on swept material** (#904 C9): a gear cut by a rack
//! (`body`), and a body on it (`part`) whose rounds name its faces.  The rack's sheet is one
//! surface over the whole of a tooth space, cut into the faces its sides, its tip and its rounds
//! made, each named by the side of the rack (#212); a gear built as one sector turned round names
//! each space's by the placement that stands there; and what a chamfer makes nothing of, the fill
//! beside a convex edge, is no operand of the body.
use gcs_core::brep::export;
use gcs_core::program::{self, Diag, Elaborated};
use gcs_core::solid::faces::BodyFaces;

type V = [f64; 3];

const TEETH: usize = 18;

/// `shaft_drive/gears.sv`'s helical gear, `beta` its helix (nothing: a spur gear), 4 mm wide and
/// bored 7 mm; and a body on it, `more` said of that.
fn gear(beta: f64, more: &str) -> Elaborated {
    let gears = include_str!("../../examples/shaft_drive/gears.sv");
    crate::common::parsed::determined(&format!("{gears}
g := Helical(N: {TEETH}, mn: 1mm, alpha: 20deg, beta: {beta}deg, hand: 1, width: 4mm, ha: 0.8mm, hf: 1mm,
  backlash: 0mm, bore: 7mm, edge: 0mm, hub_r: 0mm, hub_from: 0mm, hub_to: 0mm)
part := solid(g.body)
{more}"))
}

/// What the document's solids are refused for.
fn said(e: &Elaborated) -> Vec<Diag> { program::solid_diagnostics(&e.sketch, &e.map, &e.program) }

/// The middle of the box of face `fi`'s vertices.
fn middle(faces: &BodyFaces, fi: usize) -> V {
    let (b, mm, _) = faces.brep();
    let ps: Vec<V> = b.faces()[fi].loops.iter().flatten()
        .flat_map(|c| b.edges()[c.edge.index()].v.map(|v| b.vertices()[v.index()].p)).collect();
    std::array::from_fn(|k| {
        let (lo, hi) = ps.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[k]), h.max(p[k])));
        (lo + hi) / 2.0 / mm
    })
}

/// `p` turned `by` radians about the gear's axis.
fn turned(p: V, by: f64) -> V {
    let (s, c) = by.sin_cos();
    [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]
}

/// Every tooth space's faces are named by the rack's sides and by the space: `indexed[k]`'s the
/// first's turned `k` pitches, its flanks either side of it and its root inmost.
fn spaces_named(beta: f64) {
    let e = gear(beta, "");
    let body = fixtures::solid(&e, "g.body");
    let faces = BodyFaces::read(&e.sketch, body).unwrap();
    let at = |k: usize, side: &str| -> V {
        let name = format!("indexed[{k}].{side}");
        let found: Vec<usize> = (0..faces.paths().len()).filter(|&i| faces.paths()[i].text() == name).collect();
        assert_eq!(found.len(), 1, "one face `{name}` among {:?}", faces.paths().iter().map(|p| p.text()).collect::<Vec<_>>());
        middle(&faces, found[0])
    };
    for side in ["tip", "left", "right"] {
        let first = at(0, side);
        for k in 0..TEETH {
            let (p, q) = (at(k, side), turned(first, k as f64 * std::f64::consts::TAU / TEETH as f64));
            // (a box's middle turns with it only in height and in what is near it: a pitch is 3 mm)
            assert!((0..3).all(|i| (p[i] - q[i]).abs() < 0.5), "`indexed[{k}].{side}` stands at {p:?}, not {q:?}");
        }
    }
    let (left, right, tip) = (at(0, "left"), at(0, "right"), at(0, "tip"));
    assert!(left[1] * right[1] < 0.0, "the flanks stand either side of the space: {left:?}, {right:?}");
    assert!(tip[0].hypot(tip[1]) < left[0].hypot(left[1]), "the tip cut the root: {tip:?} against {left:?}");
}

#[test]
fn a_spur_gears_spaces_are_named_by_the_racks_sides_and_by_the_space() { spaces_named(0.0) }

#[test]
fn a_helical_gears_spaces_are_named_by_the_racks_sides_and_by_the_space() { spaces_named(20.0) }

/// The bore's chamfer on the body built on the gear: what it takes is the closed form's, a triangle
/// turned about the axis.
#[test]
fn a_chamfer_of_a_face_no_cut_made_builds_on_a_gear() {
    let volume = |more: &str| {
        let e = gear(0.0, more);
        assert!(said(&e).is_empty(), "{:?}", said(&e));
        let part = fixtures::solid(&e, "part");
        gcs_core::brep::props::volume(BodyFaces::whole(&e.sketch, part).unwrap().brep().0)
    };
    let (d, r) = (0.2, 3.5);
    let taken = volume("") - volume(&format!("part.g.body.blank.near chamfer(d: {d}mm) part.g.body.blank.bore_cut.bore_c"));
    let formed = std::f64::consts::TAU * (d * d / 2.0) * (r + d / 3.0);
    assert!((taken - formed).abs() < 1e-6, "the chamfer took {taken} mm³, a triangle turned {formed}");
}

/// A tooth's end: its flank goes on into the round at the root as one fitted sheet, along the whole
/// of which the kernel would run the chamfer, so a chamfer of the flank's own edge is refused,
/// naming both faces as the drawing does, and never left unmade with nothing said.
#[test]
fn a_chamfer_along_one_face_of_a_sheet_is_refused_by_name() {
    let e = gear(0.0, "part.g.body.blank.near chamfer(d: 0.1mm) part.g.body.indexed[0].left");
    let part = fixtures::solid(&e, "part");
    let (built, _) = crate::common::saying(|say| export::exact(&e.sketch, part, None, None, say));
    let refused = built.err().expect("a chamfer of one face of a sheet built");
    for part in ["`part.g.body.indexed[0].left` meet)", "indexed[0].left` goes on into", "as one fitted sheet"] {
        assert!(refused.message.contains(part), "no {part:?} in: {}", refused.message);
    }
}
