//! **A solid said to be a part and used as a tool** (W208, #1056; `program::cutters`): what each
//! reading names, and what says nothing either way and is left alone.

use crate::common::parsed::read;

/// What the lint says of a drawing with three pins on a plate and `rest`: the statement each
/// finding is at, and its message.
fn said(rest: &str) -> Vec<(String, String)> {
    let e = read(&format!("unit mm\nuse std\nuse std.solids (cut)\nuse std.place (coords)\n\
        steel := material(E: 200GPa, nu: 0.3)\n\
        component Bar(at: point, r: Length) gives (body: solid) {{\n  in at.plane {{\n    \
        c := circle(center: at) hint(r: 5)\n    radius(r) c\n  }}\n  \
        body := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n}}\n\
        component Trim(at: point) gives (body: solid) {{\n  in at.plane {{\n    \
        c := radius(3mm) circle(center: at)\n    d := radius(1mm) circle(center: at)\n  }}\n  \
        body := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n  \
        construction hole := solid(std.solids.Prism(face(d), from: -1mm, to: 6mm))\n  \
        hole cut body\n}}\n\
        in std.top {{\n  repeat 3 as i {{\n    p := point hint((20 * i, 0))\n    \
        p coords(du: 20mm * i, dv: 0mm) std.top\n    q := radius(4mm) circle(center: p)\n  }}\n  \
        o := point hint((20, 30))\n  o coords(du: 20mm, dv: 30mm) std.top\n  \
        big := radius(60mm) circle(center: o)\n}}\n\
        plate := solid(std.solids.Prism(face(big), from: 0mm, to: 5mm))\n{rest}"));
    gcs_core::program::cutters(&e, &e.sketch).iter()
        .map(|d| (format!("{}: {}", d.code.as_str(), d.span.slice(e.text())), d.message.clone()))
        .collect()
}

const PINS: &str = "repeat 3 as i {\n  pin := solid(std.solids.Prism(face(q[i]), from: 0mm, to: 5mm))\n}\n";

/// One copy left out of its cut is exported beside the ones that cut; every one cut with, or none,
/// or every one said to be `construction`, is no such thing.
#[test]
fn a_copy_that_is_a_part_beside_ones_that_cut_is_named() {
    let out = said(&format!("{PINS}pin[0] cut plate\npin[1] cut plate\n"));
    assert_eq!(out.len(), 1, "{out:?}");
    assert!(out[0].0.starts_with("W208: pin :="), "{out:?}");
    assert!(out[0].1.contains("`pin[2]` is a part and `pin[0]`"), "{out:?}");
    assert!(out[0].1.contains("`pin[0] cut plate`"), "{out:?}");
    let each = PINS.replace("5mm))\n}", "5mm))\n  pin cut plate\n}");
    assert!(each != PINS);
    assert_eq!(said(&each), []);
    assert_eq!(said(PINS), []);
    let scaffold = PINS.replace("pin :=", "construction pin :=");
    assert_eq!(said(&format!("{scaffold}pin[0] cut plate\n")), []);
}

/// A solid made of a material is said to be a part, and one only cut with is none, whether it cuts
/// itself or a tool is made of it; one that is a part's stock beside, or says nothing, is left.
#[test]
fn a_cutter_of_a_material_is_named() {
    let bar = "bar := solid(std.solids.Prism(face(q[0]), from: 0mm, to: 5mm)) of steel\n";
    for rest in ["bar cut plate\n", "seat := solid(bar)\nseat cut plate\n"] {
        let out = said(&format!("{bar}{rest}"));
        assert_eq!(out.len(), 1, "{rest}: {out:?}");
        assert!(out[0].0.starts_with("W208: bar :="), "{out:?}");
        assert!(out[0].1.contains("is made of `steel`"), "{out:?}");
    }
    assert_eq!(said(&format!("{bar}kept := solid(bar)\nbar cut plate\n")), []);
    assert_eq!(said(&format!("{}bar cut plate\n", bar.replace(" of steel", ""))), []);
}

/// A definition of a bare shape is a rod in one place and a bore in another; one of a worked part
/// is a part wherever it stands, and an instance that cuts is one the export leaves out.
#[test]
fn an_instance_of_a_worked_part_that_cuts_is_named() {
    let two = |of: &str| said(&format!("a := {of}\nb := {}\nb.body cut plate\n",
        of.replace("p[0]", "p[1]")));
    assert_eq!(two("Bar(p[0], r: 3mm)"), []);
    let out = two("Trim(p[0])");
    assert_eq!(out.len(), 1, "{out:?}");
    assert!(out[0].1.contains("`a.body` is a part and `b.body`"), "{out:?}");
    // said to be a tool, it is one
    assert_eq!(said("a := Trim(p[0])\nconstruction b := Trim(p[1])\nb.body cut plate\n"), []);
}

/// What the lint says of an example, by its name in the library.
fn named(name: &str) -> Vec<String> {
    let Some(e) = fixtures::example(name) else { return Vec::new() };
    gcs_core::program::cutters(&e, &e.sketch).iter()
        .map(|d| format!("{name}: {}", d.message)).collect()
}

/// A gear is a part of a planetary box and, inside the definition of its ring, the shaper that
/// cuts it: two uses of one definition that say nothing of each other.
#[test]
fn a_definition_that_cuts_inside_another_is_left_alone() {
    assert_eq!(named("shaft_drive/planetary.sv"), Vec::<String>::new());
}

/// **The library is quiet**: no document in it, elaborated as `solventc` reads it, is told a solid
/// is both.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: every example elaborated")]
fn no_document_of_the_library_is_named() {
    let said: Vec<String> = fixtures::example_names().iter().flat_map(|n| named(n)).collect();
    assert!(said.is_empty(), "{}", said.join("\n"));
}
