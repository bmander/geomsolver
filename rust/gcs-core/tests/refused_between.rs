//! **A solid is made of what it names, whatever is refused between them.**  A solid may name one
//! declared below it; one refused on the way moved every later solid down a place, and the body
//! built already kept the place it was given: made of the next solid without a word, or of none,
//! which stopped the reader.

use gcs_core::model::{EntRef, SolidDef};
use gcs_core::program::Elaborated;

/// Two discs and two lines that close no face, `written` in the document over them.
fn read(written: &str) -> Elaborated {
    let text = format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\n\
        c := circle(center: std.origin) hint(r: 3)\nradius(3) c\n\
        d := circle(center: std.origin) hint(r: 9)\nradius(9) d\n\
        a := line(std.origin, hint((5, 5)))\nb := line(std.origin, hint((9, 5)))\n{written}");
    let (p, errors) = crate::common::parse(&text);
    assert!(errors.is_empty(), "{errors:?}\n{text}");
    gcs_core::program::elaborate(&p)
}

fn prism(name: &str, over: &str) -> String {
    format!("{name} := solid(std.solids.Prism(face({over}), from: -5, to: 5))\n")
}

/// What each solid is made of, by name: every solid its term holds.
fn made_of(e: &Elaborated, name: &str) -> Vec<String> {
    let found = std::cell::RefCell::new(Vec::new());
    let at = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`: {:?}", e.diags));
    assert_eq!(e.sketch.solids[at.i()].name, name, "a name bound to another solid");
    e.sketch.solids[at.i()].def.remapped(&|x: EntRef| {
        if x.kind == gcs_core::model::EntKind::Solid {
            found.borrow_mut().push(e.sketch.solids[x.i()].name.clone());
        }
        Some(x)
    });
    found.into_inner()
}

/// The ways a document writes a solid over another, `peg`.
const OVER: [&str; 4] = ["solid(peg)", "solid({ p | p in peg })",
    "solid({ p | p distance(<= 1mm) peg })", "solid({ p | p distance(<= 1mm) peg.near })"];

/// With another solid in reach the body was made of that one; with none, of no solid at all.
#[test]
fn a_body_is_made_of_the_solid_it_names_past_a_refused_one() {
    for over in OVER {
        for last in [String::new(), prism("last", "d")] {
            let kept = format!("kept := {over}\n");
            let e = read(&format!("{kept}{}{}{last}", prism("bad", "a, b"), prism("peg", "c")));
            assert_eq!(made_of(&e, "kept"), ["peg"], "{over}");
            assert!(e.map.ent_named("bad").is_none());
        }
    }
    // through a body of it, and past two
    let e = read(&format!("other := solid(kept)\n{}kept := solid(peg)\n{}{}{}cut_by := \
        solid(last)\n", prism("bad", "a, b"), prism("worse", "b, a"), prism("peg", "c"),
        prism("last", "d")));
    assert_eq!(made_of(&e, "other"), ["kept"]);
    assert_eq!(made_of(&e, "kept"), ["peg"]);
    assert_eq!(made_of(&e, "cut_by"), ["last"]);
}

/// The solid named is itself the one refused: what is over it is refused with it, as it is
/// written below it, and is never made of the next.
#[test]
fn a_body_over_a_refused_solid_is_refused_with_it() {
    let says = |e: &Elaborated| {
        let mut out: Vec<_> = e.errors().map(|d| d.message.clone()).collect();
        // a face a statement writes in place is named by where it stands in the text
        out.iter_mut().for_each(|m| if m.contains("`#a") { *m = "no such face".into() });
        out.sort();
        out
    };
    for over in OVER {
        let (kept, bad) = (format!("kept := {over}\non := solid(kept)\n"), prism("peg", "a, b"));
        let (above, below) = (read(&format!("{kept}{bad}{}", prism("last", "d"))),
                              read(&format!("{bad}{kept}{}", prism("last", "d"))));
        for e in [&above, &below] {
            assert!(["kept", "on", "peg"].iter().all(|n| e.map.ent_named(n).is_none()), "{over}");
            assert_eq!(e.sketch.solids.len(), 1, "{over}");
            assert!(matches!(e.sketch.solids[0].def, SolidDef::Prism { .. }));
            assert_eq!(e.map.ent_named("last"), Some(EntRef::solid(0)));
        }
        assert_eq!(says(&above), says(&below), "{over}");
    }
}
