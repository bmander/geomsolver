//! Indexing a block's copies from outside: `p[1]` is copy 1 of a declaration, and `cyl[0].small`
//! is a point of copy 0's *instance* `cyl` — the copy's absolute prefix, and the rest of the path
//! read under it, greedily, as every other reference is.

use gcs_core::program::elaborate;
use crate::common::parse;

#[test]
fn an_instance_inside_a_copy_is_indexed_like_a_declaration() {
    let src = "\
component Rung(a: point) gives (b: point) {
  b := point hint((a.x + 10mm, a.y))
  l := line(a, b)
  a distance(10) b
  horizontal l
}
repeat 3 as i {
  p := point hint((0, i * 20))
  r := Rung(p)
}
fix((0, 0)) p[0]
p[1] distance(5) r[2].b
r[0].b distance(20, along: v) r[1].b
";
    let (prog, errs) = parse(&crate::common::front(src));
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    assert_eq!(e.sketch.lines.len(), 3);
    // `r[2].b` reached copy 2's rung's port, so the distance names two distinct points
    let c = e.sketch.constraints.iter().find(|c| c.kind == gcs_core::constraints::CKind::Distance && (c.args[2].num() - 5.0).abs() < 1e-12).expect("the distance");
    assert_ne!(c.args[0].ent(), c.args[1].ent());
}

/// A name published for `e`, sorted: what a report, a pick and a reference read (`public_path`).
fn published(e: &gcs_core::program::Elaborated, leaf: &str) -> Vec<String> {
    let mut out: Vec<String> = e.map.names.values().flatten()
        .map(|n| gcs_core::program::public_path(n))
        .filter(|n| n.split(['.', '[']).next() == Some(leaf)).collect();
    out.sort();
    out
}

/// **A copy of a block within a block's copy has an index of each** ([0.322]), the outermost
/// first: `p[0][1]` is what it is published as and what a reference to it reads, from outside the
/// blocks and from inside one, `p[1]` in the outer block's body its own copy's.  A `when` is no
/// block of copies and adds no index, and an instance a copy holds is read past its own.
#[test]
fn a_copy_in_a_copy_is_named_by_an_index_of_each_block() {
    let src = "\
component Row(x: Length) gives (h: point) {
  repeat 3 as j {
    h := point
    fix((x + 100mm * (j + 1), 1mm)) h
  }
}
repeat 2 as i {
  repeat 3 as j {
    p := point
    fix((10 * i, j)) p
  }
  inner := line(p[0], p[2])
  when i == 1 { repeat 2 as j { w := point
    fix((50, 50 + j)) w } }
  row := Row(x: 10mm * i)
}
cycle 3 as i { repeat 2 as j { when j == 1 { c := point
  fix((-10 * i, -j)) c } } }
across := line(p[0][2], p[1][0])
far := line(row[0].h[2], row[1].h[0])
odd := line(w[1][1], c[2][1])
";
    let (prog, errs) = parse(&crate::common::front(src));
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    assert_eq!(published(&e, "p"), ["p[0][0]", "p[0][1]", "p[0][2]", "p[1][0]", "p[1][1]", "p[1][2]"]);
    assert_eq!(published(&e, "w"), ["w[1][0]", "w[1][1]"]);
    assert_eq!(published(&e, "c"), ["c[0][1]", "c[1][1]", "c[2][1]"]);
    let ends = |name: &str| {
        let key = e.map.names.iter()
            .find(|(_, ns)| ns.iter().any(|n| gcs_core::program::public_path(n) == name))
            .unwrap_or_else(|| panic!("{name}")).0;
        let l = &e.sketch.lines[key.i()];
        [l.p1, l.p2].map(|p| {
            let p = &e.sketch.points[p as usize];
            [p.x, p.y].map(|k| e.sketch.params[k as usize].value)
        })
    };
    assert_eq!(ends("across"), [[0.0, 2.0], [10.0, 0.0]]);
    assert_eq!(ends("inner[1]"), [[10.0, 0.0], [10.0, 2.0]]);
    assert_eq!(ends("far"), [[300.0, 1.0], [110.0, 1.0]]);
    assert_eq!(ends("odd"), [[50.0, 51.0], [-20.0, -1.0]]);
}

/// **An index short of a nested copy's, or one too many, is refused** ([0.322]), the copies said
/// by their full names: never read as one block's index over every copy of the other's.
#[test]
fn an_index_short_of_a_nested_copy_is_refused_with_the_full_names() {
    let refusal = |r: &str| {
        let src = format!("repeat 2 as i {{ repeat 2 as j {{ p := point\n  fix((i, j)) p }} }}\n\
                           repeat 2 as i {{ o := point\n  fix((i, 9)) o }}\n\
                           q := point\nq coincident {r}\n");
        let (prog, errs) = parse(&crate::common::front(&src));
        assert!(errs.is_empty(), "{errs:?}");
        let e = elaborate(&prog);
        let said = e.errors().find(|d| d.code == gcs_core::program::Code::E101)
            .unwrap_or_else(|| panic!("{r} is read")).message.clone();
        said
    };
    for r in ["p[1]", "p[0][1][0]"] {
        let m = refusal(r);
        assert!(m.starts_with(&format!("no such entity: `{r}`: `p` is made in 2 blocks")), "{m}");
        assert!(["`p[0][0]`", "`p[0][1]`", "`p[1][0]`", "`p[1][1]`"].iter().all(|c| m.contains(c)), "{m}");
    }
    let m = refusal("o[0][1]");
    assert!(m.contains("made in one block and takes one index: `o[0]`, `o[1]`"), "{m}");
    // of the right number, and past the last copy: no such entity, and nothing more to say
    assert_eq!(refusal("p[1][5]"), "no such entity: `p[1][5]`");
}

/// **A name two solids share picks neither, and each by its number** (`Sketch::solid_called`): in
/// the order they are written, the ninth statement before the tenth, and never by a key.
#[test]
fn solids_of_one_name_are_picked_by_their_number() {
    let blocks: String = (1..=6).map(|h| format!(
        "repeat 1 as i {{ pad := solid(std.solids.Prism(loop, from: 0mm, to: {h}mm)) }}\n")).collect();
    let src = format!("unit mm\nuse std\nuse std.solids\nin std.top {{\n  loop := step(u: 5mm, \
                       v: 0mm) (ab := line) -> step(v: 5mm) (bc := line) -> step(u: 0mm) (cd := \
                       line) -> step(v: 0mm) (da := line) -> close\n}}\n{blocks}");
    let e = crate::common::build(&src);
    let sk = &e.sketch;
    let m = sk.solid_called("pad[0]").unwrap_err();
    assert!(m.starts_with("`pad[0]` names 6 solids: say which, `pad[0] (1)`, `pad[0] (2)`"), "{m}");
    assert!(m.contains("a name of its own") && !m.contains('#'), "{m}");
    // written in turn 1 to 6 high
    let policy = gcs_core::solid::ApproximationPolicy::from_unit(0.0);
    let tall = |i: usize| sk.evaluated_solid(i, policy).unwrap().world_bounds();
    for k in 1..=6 {
        let i = sk.solid_called(&format!("pad[0] ({k})")).unwrap();
        assert!((tall(i).hi[2] - tall(i).lo[2] - k as f64).abs() < 1e-9, "{k}");
        assert!(sk.solid_called(&sk.solids[i].name).is_err(), "a key picks none");
    }
    assert!(sk.solid_called("pad[0] (7)").is_err());
}

/// **What the diagnosis and the report say of a copy is its public name**, never the key it is
/// held by: a conflict within a copy, and a name two blocks of one scope both make, which no
/// index tells apart and the report numbers.
#[test]
fn a_report_of_a_copy_holds_no_key() {
    let e = crate::common::build(&crate::common::front(
        "repeat 2 as i { a := point\n  b := point\n  fix((10 * i, 0)) a\n  a distance(5) b }\n\
         repeat 1 as i { a := point\n  fix((70, 7)) a }\n"));
    let said: Vec<String> = e.sketch.user_constraints().iter()
        .map(|c| gcs_core::io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r))).collect();
    assert_eq!(said, ["a[0] distance(5) b[0]", "a[1] distance(5) b[1]"]);
    let rows = gcs_core::report::positions(&e.sketch, &e.map);
    let at = |name: &str| rows.iter().filter(|(n, _)| n == name).map(|r| r.1).collect::<Vec<_>>();
    assert!(rows.iter().all(|(n, _)| !n.contains('#')), "{rows:?}");
    assert_eq!((at("a[1].x"), at("a[0].x"), at("a[0].x (2)")), (vec![10.0], vec![0.0], vec![70.0]));
    assert_eq!(at("a[0].y (2)"), [7.0]);
    // and the page's names of them, no two alike and none left out
    let each: Vec<String> =
        e.map.said_each().into_values().filter(|n| n.starts_with("a[")).collect();
    assert_eq!(each, ["a[0]", "a[1]", "a[0] (2)"]);
}
