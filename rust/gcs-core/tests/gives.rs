//! **What a component gives** (§8.3 [0.417], #2015): `component Shaft(…) gives (nose: face) { … }`.
//! From outside, an instance has the names it gives, each as far as its type goes, and its own
//! frame; any other is E101, and a component that says nothing gives nothing.
use gcs_core::program::Code;
use crate::common::linked::{build, linked_with, solved};

/// The errors a document comes to, each its code and message.
fn errors(src: &str) -> Vec<(Code, String)> {
    build(src).errors().map(|d| (d.code, d.message.clone())).collect()
}

/// That exactly one error is said, of that code, its message holding each of `words`, where
/// `at` is written.
fn said(src: &str, code: Code, words: &[&str], at: &str) {
    let e = build(src);
    let errs: Vec<_> = e.errors().collect();
    assert_eq!(errs.len(), 1, "{errs:#?}\n{src}");
    assert_eq!(errs[0].code, code, "{}", errs[0].message);
    for w in words {
        assert!(errs[0].message.contains(w), "`{}` does not say `{w}`", errs[0].message);
    }
    let text = &src[errs[0].span.lo as usize..errs[0].span.hi as usize];
    assert!(text.contains(at), "said at `{text}`, not `{at}`: {}", errs[0].message);
}

/// A part with an inside, and an assembly of it, each `{gives}` what the test says, `{read}` what
/// the document reads of the assembly.
fn unit(part: &str, whole: &str, read: &str) -> String {
    format!("\
unit mm
use std
use std.place (horizontal)
interface Ends {{ near: point, side: line }}
interface Part {{ tip: point }}
component Reader(g: group) {{ claim g.tip distance(0mm) g.tip }}
component Bar(r: Length) {part} {{
  w := 2 * r
  in std.front {{
    root := point
    tip := point
    edge := line(root, tip)
  }}
  root coincident std.origin
  root horizontal tip
  root distance(r) tip
}}
component Pair(r: Length) {whole} {{
  half := r / 2
  bar := Bar(r: r)
  other := Bar(r: half)
  ends := {{near: bar.root, side: bar.edge}}
  sizes := {{wide: 3 * r}}
}}
pair := Pair(r: 10mm)
in std.front {{ q := point hint((1, 2)) }}
{read}
")
}

const BAR: &str = "gives (root: point, tip: point, edge: line)";

/// Every way to read a name of `pair` or of a part of it, and the one it stops at.
const READS: [(&str, &str); 20] = [
    // a name of its body, and a part of it at any depth
    ("q distance(3mm) pair.bar", "bar"),
    ("q distance(3mm) pair.bar.tip", "bar"),
    ("q distance(3mm) pair.bar.edge.p1", "bar"),
    // a number of it: given by its call, made by its body, or a part's
    ("q distance(pair.half) pair.ends.near", "half"),
    ("q distance(pair.r) pair.ends.near", "r"),
    ("q distance(pair.bar.w) pair.ends.near", "bar"),
    ("q distance(pair.sizes.wide) pair.ends.near", "sizes"),
    ("x := pair.half + 1mm", "half"),
    ("x := pair.half", "half"),
    ("other := Bar(r: pair.half)", "half"),
    ("g := {w: pair.half + 1mm}", "half"),
    ("repeat floor(pair.r / 5mm) { s := point hint((9, 1)) in std.front }", "r"),
    ("when pair.half > 4mm { s := point hint((9, 1)) in std.front }", "half"),
    ("claim pair.half > 4mm", "half"),
    // handed on whole, in an argument, a group and a curve
    ("Reader(pair.bar)", "bar"),
    ("g := {a: pair.bar}\nReader(g.a)", "bar"),
    ("claim pair.bar.tip distance(10mm) pair.ends.near", "bar"),
    ("in std.front { l := line(q, pair.bar.tip) }", "bar"),
    ("k := trace(pair.bar.tip over r in (5mm, 10mm))", "bar"),
    ("repeat e in [pair.bar.tip] { q distance(3mm) e }", "bar"),
];

/// Every name either component makes, given.
const WHOLE: [&str; 2] = [
    "gives (root: point, tip: point, edge: line, w: Length, r: Length)",
    "gives (bar: group, other: group, ends: group, sizes: group, half: Length, r: Length)",
];

/// The issue's table: every way to read what the component did not say it gives.
#[test]
fn what_is_not_given_is_no_name_outside() {
    let whole = "gives (ends: Ends)";
    for (read, name) in READS {
        let src = unit(BAR, whole, read);
        let errs = errors(&src);
        assert!(!errs.is_empty(), "nothing said of `{read}`");
        assert!(errs.iter().all(|(c, _)| *c == Code::E101), "{read}: {errs:#?}");
        assert!(errs.iter().any(|(_, m)| m.contains(&format!("`{name}`"))
            && m.contains("`Pair` does not give") && m.contains("`ends`")), "{read}: {errs:#?}");
        assert_eq!(errs.len(), 1, "{read}: {errs:#?}");
        // and where it says nothing of what it gives it gives nothing, `gives ()` or not
        let none = |gives: &str| errors(&unit(BAR, gives, read));
        let errs = none("");
        assert!(errs.len() <= 2 && errs.iter().all(|(c, m)| *c == Code::E101
            && m.ends_with("`Pair` does not give: it gives nothing")), "{read}: {errs:#?}");
        assert_eq!(errs, none("gives ()"), "{read}");
    }
}

/// A curve over an instance written in place, which is no name of the document's.
#[test]
fn a_curve_is_of_a_point_that_is_given() {
    let doc = |gives: &str| format!("\
unit mm
use std
component Arm(a: Angle) {gives} {{
  tip := point(x: 10mm * cos(a), y: 10mm * sin(a))
}}
k := trace(Arm(a: 0deg).tip over a in (0deg, 90deg))
");
    let given = errors(&doc("gives (tip: point)"));
    assert!(given.is_empty(), "{given:?}");
    for none in ["", "gives ()"] {
        said(&doc(none), Code::E101, &["`tip`", "`Arm` does not give", "gives nothing"], "tip");
    }
}

#[test]
fn what_is_given_is_read_and_solved() {
    let e = solved(&unit(BAR, "gives (ends: Ends, half: Length, sizes: group, r: Length)", "\
in std.front { s := point }
pair.ends.near distance(pair.half) s
s in pair.ends.side
pair.ends.side.p2 distance(pair.sizes.wide - 15mm - pair.r) s"));
    let s = e.sketch.point_xy(e.map.ent_named("s").unwrap().i());
    assert!((s.0.abs() - 5.0).abs() < 1e-8 && s.1.abs() < 1e-8, "{s:?}");
}

/// The definition's own body reads all of it, in a block and through a word as beside it, and an
/// instance has its own frame whatever it gives.
#[test]
fn the_body_reads_all_of_it() {
    let src = unit("gives ()", "gives ()", "q distance(4mm) pair.std.origin")
        .replace("  ends := {near: bar.root, side: bar.edge}\n", "  in std.front { k := point }\n  \
                  bar.std.origin distance(1mm) k\n");
    let e = build(&src);
    assert!(e.diags.iter().all(|d| d.code != Code::E101), "{:?}", e.diags);
}

/// A group given under an interface shows that interface's members and no more, however it is
/// handed on.
#[test]
fn a_name_is_given_as_far_as_its_type_goes() {
    let gives = "gives (bar: Part, held: Held)";
    let held = |read: &str| unit(WHOLE[0], gives, read)
        .replace("  sizes :=", "  held := {inner: bar}\n  sizes :=")
        .replace("interface Part", "interface Held { inner: Part }\ninterface Part");
    solved(&held("q distance(3mm) pair.bar.tip\nReader(pair.bar)\nReader(pair.held.inner)"));
    for read in ["claim q distance(3mm) pair.bar.root", "claim q distance(3mm) pair.held.inner.root",
                 "b := {it: pair.bar}\nclaim q distance(3mm) b.it.root",
                 "b := {it: pair.held.inner}\nclaim q distance(3mm) b.it.root",
                 "claim q distance(3mm) pair.bar.edge.p1"] {
        let name = if read.contains("edge") { "`edge`" } else { "`root`" };
        said(&held(read), Code::E101, &[name, "`Part` does not declare"], "");
    }
    // handed to a component that takes any group, and read there
    let taken = held("Reader(pair.held.inner)")
        .replace("claim g.tip distance(0mm) g.tip", "claim g.root distance(0mm) g.tip");
    said(&taken, Code::E101, &["`g.root`", "`Part` does not declare"], "g.root");
    // and a number of it is none
    let e = errors(&held("claim q distance(pair.bar.w) pair.bar.tip"));
    assert!(e.len() == 1 && e[0].0 == Code::E101 && e[0].1.contains("`w`"), "{e:?}");
}

/// A level at a time: an instance given to the outside gives what its own component does.
#[test]
fn each_level_gives_its_own() {
    let src = unit("gives (tip: point)", "gives (bar: group)", "claim q distance(3mm) pair.bar.root");
    let src = src.replace("  ends := {near: bar.root, side: bar.edge}\n", "");
    said(&src, Code::E101, &["`root`", "`Bar` does not give", "`tip`"], "pair.bar.root");
    solved(&src.replace("claim q distance(3mm) pair.bar.root", "q distance(3mm) pair.bar.tip"));
}

/// A block of material and a reader of it, `{read}` past what it is given.
fn block(gives: &str, formal: &str, read: &str) -> String {
    format!("\
unit mm
use std
use std.solids
interface Body {{ body: solid }}
interface Seat {{ seat: face }}
component Block {gives} {{
  in std.front {{
    a := point hint((0, 0))
    b := point hint((30, 0))
    c := point hint((0, 20))
    far := line(a, b)
    bc := line(b, c)
    ca := line(c, a)
    f := face(far, bc, ca)
  }}
  fix((0, 0)) a
  fix((30, 0)) b
  fix((0, 20)) c
  body := solid(std.solids.Prism(f, from: 0mm, to: 10mm))
  end := {{seat: body.far}}
}}
component Take({formal}) {{
  in std.front {{ p := point }}
  claim {read}
  fix((1, 0)) p
}}
block := Block()
")
}

/// A solid given is a solid: no name of an edge inside the part is a face of it from outside.
#[test]
fn a_solid_given_has_no_faces_past_it() {
    let past = ["`far` past a solid", "`face`"];
    let g = block("gives (body: solid)", "g: Body", "p in boundary(g.body.far.side)") + "Take(block)\n";
    said(&g, Code::E101, &past, "g.body.far");
    // and a formal handed one that was given is as whole
    let alone = block("gives (body: solid)", "b: solid", "p in boundary(b.far.side)") + "Take(block.body)\n";
    said(&alone, Code::E101, &past, "b.far");
    let direct = block("gives (body: solid)", "x: point", "p distance(1mm) p")
        + "in std.front { o := point }\nfix((1, 0)) o\nclaim o in boundary(block.body.far.side)\n";
    said(&direct, Code::E101, &past, "block.body.far");
    // a face given as a group's member is read: two blocks stand on one plane
    let face = block("gives (body: solid, end: Seat)", "x: point", "p distance(1mm) p")
        .replace("  claim p distance(1mm) p\n", "")
        + "other := Block()\nclaim block.end.seat touches other.end.seat\n";
    assert!(errors(&face).is_empty(), "{:?}", errors(&face));
    // and the solid's faces as a set are the solid's own
    let all = block("gives (body: solid)", "b: solid", "p distance(1mm) p")
        .replace("  claim p distance(1mm) p\n", "  repeat a in b.faces { q := point }\n")
        + "Take(block.body)\n";
    assert!(errors(&all).iter().all(|(c, _)| *c != Code::E101), "{:?}", errors(&all));
}

/// The words that read a body or a set read it as far as it was given: a cut, a block over a
/// solid's faces, a point in a set, a set's own body.
#[test]
fn a_set_or_a_body_not_given_is_read_by_no_word() {
    let doc = |gives: &str, read: &str| format!("\
unit mm
use std
use std.solids (cut)
use std.sets
component Plug(r: Length) gives ({gives}) {{
  in std.front {{
    a := point
    b := point
    c := point
    far := line(a, b)
    bc := line(b, c)
    ca := line(c, a)
    f := face(far, bc, ca)
  }}
  fix((0, 0)) a
  fix((3 * r, 0)) b
  fix((0, 2 * r)) c
  body := solid(std.solids.Prism(f, from: 0mm, to: 10mm))
  hole := std.sets.Ball(a, r: r)
}}
plug := Plug(r: 10mm)
in std.front {{ o := point hint((1, 2)) }}
{read}
");
    let all = "body: solid, hole: group, a: point";
    for (read, name) in [
        ("out := solid({ p | p in plug.body; p not in plug.hole })", "hole"),
        ("out := solid(plug.body)\nplug.hole cut out", "hole"),
        ("claim o in plug.hole", "hole"),
        ("o distance(1mm) plug.hole", "hole"),
        ("s := { q | q in plug.hole }\nclaim o in s", "hole"),
        ("s := { e | e in plug.body.faces; e parallel std.front }", "body"),
        ("out := solid(plug.body)", "body"),
    ] {
        let rest: Vec<&str> = all.split(", ").filter(|g| !g.starts_with(name)).collect();
        said(&doc(&rest.join(", "), read), Code::E101, &[&format!("`{name}`"),
            "`Plug` does not give"], name);
    }
}

/// `unit`'s document with what it draws and reads in its `preview`, `before` it at the top.
fn previewed(part: &str, whole: &str, before: &str, read: &str) -> String {
    let src = unit(part, whole, read);
    let at = src.find("pair := Pair").expect("it draws one");
    format!("{}{before}\npreview {{\n{}}}\n", &src[..at], &src[at..])
}

/// A file's `preview` reads the file's own components whole (§8.3 [0.416]), and nothing else of the
/// file does: not a statement beside it, nor a document that uses the file.
#[test]
fn a_preview_reads_its_own_file_whole() {
    let whole = "gives (ends: Ends)";
    for (read, name) in READS {
        // (`pair.bar.w` neither component gives: at each level it is the file's own)
        for whole in [whole, "gives ()"] {
            // it comes to what it does where all of it is given
            let (src, open) = (previewed(BAR, whole, "", read),
                               previewed(WHOLE[0], WHOLE[1], "", read));
            assert_eq!(errors(&src), errors(&open), "{read}");
            let drawn = !read.ends_with(" pair.bar") && !read.contains("trace");
            assert!(!drawn || errors(&open).is_empty(), "{read}: {:#?}", errors(&open));
        }
        // the same read beside the preview, whatever the preview reads
        let src = unit(BAR, whole, read) + "preview {\n  m := pair.half + pair.r + pair.bar.w + \
                                            pair.sizes.wide\n}\n";
        let errs = errors(&src);
        assert!(errs.len() == 1 && errs[0].0 == Code::E101
                    && errs[0].1.contains(&format!("`{name}`")),
                "{read}: {errs:#?}");
        // and from a document that uses the file, which has no part of its preview
        let file = previewed(BAR, whole, "", read);
        let of = |r: &str| r.replace("Reader(", "pairs.Reader(").replace("Bar(", "pairs.Bar(");
        let src = format!("unit mm\nuse std\nuse pairs\npair := pairs.Pair(r: 10mm)\n\
                           in std.front {{ q := point hint((1, 2)) }}\n{}\n", of(read));
        let (p, d) = linked_with(&src, &|m| (m == "pairs").then(|| file.clone()));
        assert!(d.is_empty(), "{d:?}");
        let errs: Vec<_> = gcs_core::program::elaborate(&p).errors()
            .map(|d| (d.code, d.message.clone())).collect();
        assert!(errs.len() == 1 && errs[0].0 == Code::E101
                    && errs[0].1.contains(&format!("`{name}`")),
                "{read}: {errs:#?}");
    }
    // a number it reads is the instance's, in a definition, a dimension, a call and a block
    let e = solved(&previewed(BAR, whole, "", "\
m := pair.half + pair.bar.w + pair.sizes.wide
far := Bar(r: pair.half)
when pair.half > 4mm { s := point hint((9, 1)) in std.front
  pair.bar.root distance(pair.r - 1mm) s
  s horizontal pair.bar.root }
q distance(m) pair.bar.root
q horizontal pair.bar.root"));
    let at = |n: &str| {
        let p = e.map.ent_named(n).unwrap_or_else(|| panic!("no {n}"));
        e.sketch.point_xy(p.i()).0.abs()
    };
    assert!((at("far.tip") - 5.0).abs() < 1e-6 && (at("s") - 9.0).abs() < 1e-6
        && (at("q") - 55.0).abs() < 1e-6, "{} {} {}", at("far.tip"), at("s"), at("q"));
    // a number of what it hands on is read there as it would be anywhere, also through another
    // call, and whether or not the preview reads it itself; and one given is
    let size = |bar: &str, read: &str| previewed(bar, whole, "\
component Size(g: group) gives () { w := g.w * 2 }
component Deep(h: group) gives () { size := Size(h) }", read);
    for read in ["Size(pair.bar)", "Deep(pair.bar)", "m := pair.bar.w\n  Size(pair.bar)",
                 "m := pair.bar.w\n  Deep(pair.bar)"] {
        said(&size(BAR, read), Code::E101, &["`w`", "`Bar` does not give"], "g.w");
        let given = size(&BAR.replace(")", ", w: Length)"), read);
        assert!(errors(&given).is_empty(), "{read}: {:?}", errors(&given));
    }
    // what it reads in a call beside it is refused there
    said(&previewed(BAR, whole, "other := Bar(r: pair.half)", "m := pair.half"), Code::E101,
         &["`half`", "`Pair` does not give"], "pair.half");
}

/// Of another file's component a preview reads what it gives, through one of its own file's too;
/// and what it hands on is read as it would be anywhere.
#[test]
fn a_preview_reads_no_other_file_whole_and_hands_none_on() {
    let parts = "\
unit mm
use std
component Pin(r: Length) gives (tip: point) {
  in std.front { tip := point
  root := point }
  root coincident std.origin
  tip distance(r) root
  tip level(v) root
}
";
    let errs = |read: &str| {
        let src = format!("\
unit mm
use std
use parts
component Unit() gives () {{ pin := parts.Pin(r: 3mm) }}
component Take(g: group) {{ claim g.pin.tip distance(0mm) g.pin.tip }}
preview {{
  pin := parts.Pin(r: 3mm)
  u := Unit()
  in std.front {{ q := point }}
  {read}
}}
");
        let (p, d) = linked_with(&src, &|m| (m == "parts").then(|| parts.to_string()));
        assert!(d.is_empty(), "{d:?}");
        gcs_core::program::elaborate(&p).errors().map(|d| (d.code, d.message.clone()))
            .collect::<Vec<_>>()
    };
    for read in ["claim q distance(1mm) pin.tip", "claim q distance(1mm) u.pin.tip"] {
        assert!(errs(read).is_empty(), "{read}: {:?}", errs(read));
    }
    for (read, by) in [("claim q distance(1mm) pin.root", "`Pin`"), ("m := pin.r", "`Pin`"),
                       ("claim q distance(1mm) u.pin.root", "`Pin`"), ("m := u.pin.r", "`Pin`"),
                       ("Take(u)", "`Unit`")] {
        let e = errs(read);
        assert!(!e.is_empty() && e.iter().all(|(c, m)| *c == Code::E101
            && m.contains(&format!("{by} does not give"))), "{read}: {e:?}");
    }
    // a solid of its own file has its faces there, and is whole to whatever it is handed to
    let preview = |formal: &str, far: &str, read: &str| {
        let src = block("gives (body: solid)", formal, &format!("p in boundary({far}.side)"));
        let at = src.find("block := Block()").expect("it draws one");
        format!("{}preview {{\n{}{read}\n}}\n", &src[..at], &src[at..])
    };
    let own = preview("b: solid", "b.far", "in std.front { o := point hint((1, 0)) }\n\
                                            o in boundary(block.body.far.side)");
    assert!(errors(&own).is_empty(), "{:?}", errors(&own));
    let past = ["`far` past a solid"];
    said(&preview("b: solid", "b.far", "Take(block.body)"), Code::E101, &past, "b.far");
    said(&preview("g: Body", "g.body.far", "Take(block)"), Code::E101, &past, "g.body.far");
}

/// What a component says it gives is held to its text, whether or not anything draws it.
#[test]
fn what_is_given_is_defined() {
    let doc = |gives: &str| format!("\
unit mm
use std
component Lug(r: Length) gives ({gives}) {{
  a := point
  when r > 3mm {{ c := point }}
  repeat 3 {{ d := point
    e := 2 * r }}
  when r > 2mm {{ f := 2 * r }}
}}
");
    assert!(errors(&doc("a: point, r: Length")).is_empty());
    said(&doc("a: point, nose: face"), Code::E101, &["`Lug` gives `nose`", "defines nothing"], "nose");
    for block in ["e", "f"] {
        said(&doc(&format!("{block}: Length")), Code::E103, &[&format!("`{block}`"),
             "no value outside the block"], block);
    }
    said(&doc("a: point, a: point"), Code::E001, &["`a` is given twice"], "a");
    said(&doc("a: Side"), Code::E103, &["`a`", "a side is a word"], "a");
    said(&doc("a: Nose"), Code::E101, &["`Nose`"], "Nose");
}

/// And its type to what an instance makes, said at the definition, once.
#[test]
fn what_is_given_is_of_its_type() {
    let doc = |gives: &str| unit(BAR, &format!("gives ({gives})"), "twin := Pair(r: 4mm)");
    solved(&doc("bar: Part, ends: Ends, half: Length, sizes: group, r: Length"));
    for (gives, at, words) in [
        ("bar: line", "bar: line", ["`bar` is an instance or a group", "`Pair` gives a line"]),
        ("half: point", "half: point", ["`half` is no geometry", "`Pair` gives a point"]),
        ("half: Angle", "half: Angle", ["`half` is Angle", "this is Length"]),
        ("bar: Length", "bar: Length", ["`bar` is no number", "`Pair` gives a Length"]),
        ("ends: Part", "ends: Part", ["`ends` has no `tip`", "`Part` asks for"]),
        ("sizes: Ends", "sizes: Ends", ["`sizes` has no `near`", "`Ends` asks for"]),
    ] {
        let errs = errors(&doc(gives));
        assert!(!errs.is_empty(), "nothing said of `{gives}`");
        assert!(words.iter().all(|w| errs[0].1.contains(w)), "{gives}: {errs:?}");
        let e = build(&doc(gives));
        let d = e.errors().next().unwrap();
        assert!(doc(gives)[d.span.lo as usize..d.span.hi as usize].contains(at));
    }
    // an entity of another kind, which the elaborator knows
    let kind = unit("gives (root: line, tip: point, edge: line)", "", "");
    said(&kind, Code::E103, &["`root` is a point", "`Bar` gives a line"], "root: line");
    // a number of a part's, through an interface
    let wide = |ty: &str| unit("gives (w: Length)", "gives (bar: Wide)",
                               "fix(x == pair.bar.w) o\nin std.front { o := point }")
        .replace("interface Part", &format!("interface Wide {{ w: {ty} }}\ninterface Part"))
        .replace("  ends := {near: bar.root, side: bar.edge}\n", "");
    let e = build(&wide("Length"));
    assert!(e.ok(), "{:?}", e.diags);
    said(&wide("Angle"), Code::E103, &["`bar.w` is Angle", "this is Length"], "bar: Wide");
}

#[test]
fn the_clause_is_a_components_own() {
    let refused = |src: &str, word: &str| {
        let (_, errs) = gcs_core::syntax::parse(src);
        assert!(errs.iter().any(|e| e.message.contains(word)), "{src}: {errs:?}");
    };
    refused("component f(a: Length) gives (a: Length) := 2 * a\n", "with a body");
    refused("component B gives (a: point in top) { a := point }\n", "drawn by its body");
    refused("component B gives (a: Length = 3) { a := 2 }\n", "no default");
    // on the line after the formals, and the word still a name elsewhere
    let (p, errs) = gcs_core::syntax::parse("\
component B(r: Length)
    gives (a: point,
           r: Length)
{
  a := point
}
gives := 3
");
    assert!(errs.is_empty(), "{errs:?}");
    let given: Vec<_> = p.components[0].gives.iter().flatten().map(|g| &g.name.text).collect();
    assert_eq!(given, ["a", "r"]);
}

/// A component of another file gives what it says to the one that uses it.
#[test]
fn a_used_file_gives_the_same() {
    let parts = "\
unit mm
use std
component Pin(r: Length) gives (tip: point) {
  in std.front { tip := point
  root := point }
  root coincident std.origin
  tip distance(r) root
  tip level(v) root
}
";
    let read = |name: &str| {
        let src = format!("unit mm\nuse std\nuse parts\npin := parts.Pin(r: 3mm)\n\
                           in std.front {{ q := point }}\nclaim q distance(1mm) pin.{name}\n");
        let (p, d) = linked_with(&src, &|m| (m == "parts").then(|| parts.to_string()));
        assert!(d.is_empty(), "{d:?}");
        let e = gcs_core::program::elaborate(&p);
        e.errors().map(|d| (d.code, d.message.clone())).collect::<Vec<_>>()
    };
    assert!(read("tip").is_empty(), "{:?}", read("tip"));
    let errs = read("root");
    assert!(errs.len() == 1 && errs[0].0 == Code::E101 && errs[0].1.contains("`Pin` does not give"),
            "{errs:?}");
}

/// A name made under a `when` is given by each instance that makes it: one whose conditions come
/// to none is told so at the definition.
#[test]
fn a_name_under_a_when_is_every_instances() {
    let doc = |calls: &str| format!("\
unit mm
use std
component Lug(r: Length, big: Int) gives (c: point, e: line) {{
  when big == 1 {{
    c := fix((r, 0mm)) point in std.top
    e := line(c, std.top.origin)
  }}
  when big == 2 {{
    c := fix((0mm, r)) point in std.top
    e := line(std.top.origin, c)
  }}
}}
{calls}
");
    solved(&doc("a := Lug(r: 2mm, big: 1)\nb := Lug(r: 2mm, big: 2)\nclaim a.e perpendicular b.e\nclaim a.c level(v) std.top.origin"));
    let e = build(&doc("a := Lug(r: 2mm, big: 1)\nb := Lug(r: 2mm, big: 3)\nc := Lug(r: 1mm, big: 3)"));
    let errs: Vec<_> = e.errors().collect();
    assert_eq!(errs.len(), 2, "{errs:#?}");
    for (d, name) in errs.iter().zip(["c", "e"]) {
        assert!(d.code == Code::E103 && d.message.contains(&format!("`Lug` gives `{name}`"))
            && d.message.contains("only under a `when`"), "{d:?}");
    }
}

/// A name made in a block that repeats is given a copy at a time, each of its type.
#[test]
fn a_repeated_name_is_given_by_its_copies() {
    let doc = |gives: &str, read: &str| format!("\
unit mm
use std
component Row(pitch: Length) gives ({gives}) {{
  repeat 4 as i {{
    p := point in std.top
    fix((i * pitch, 0mm)) p
    other := fix((i * pitch, 1mm)) point in std.top
  }}
}}
row := Row(pitch: 3mm)
in std.top {{ q := point hint((5mm, 2mm)) }}
{read}
");
    let e = solved(&doc("p: point", "q coincident row.p[2]"));
    let q = e.sketch.point_xy(e.map.ent_named("q").unwrap().i());
    assert!((q.0 - 6.0).abs() < 1e-9 && q.1.abs() < 1e-9, "{q:?}");
    said(&doc("p: point", "q coincident row.other[2]"), Code::E101, &["`other`", "`Row` does not give"],
         "row.other[2]");
    said(&doc("p: line", ""), Code::E103, &["is a point", "`Row` gives a line"], "p: line");
}

/// A family of sets gives what its braces make beside its point; the instance is the set, whose
/// surface is its own.
#[test]
fn a_family_of_sets_gives_what_it_makes() {
    let doc = |gives: &str, read: &str| format!("\
unit mm
use std
component Rod(r: Length){gives} := {{ q |
  spine := line(std.origin, top)
  top := fix((0mm, 30mm)) point in std.front
  q distance(<= r) spine
}}
rod := Rod(r: 4mm)
in std.front {{ p := point hint((9mm, 20mm)) }}
{read}
");
    for (gives, read) in [(" gives (spine: line)", "p distance(4mm) rod.spine"), ("", "claim p distance(<= 99mm) std.origin")] {
        let errs = errors(&doc(gives, read));
        assert!(errs.iter().all(|(c, _)| *c != Code::E101), "{errs:?}");
    }
    said(&doc("", "p distance(4mm) rod.spine"), Code::E101, &["`spine`", "`Rod` does not give"], "rod.spine");
    said(&doc(" gives (nose: line)", ""), Code::E101, &["`Rod` gives `nose`", "defines nothing"], "nose");
}

/// A face a component is handed is the face it was: on its surface, past its side, and through a
/// word, whether it came as a member of a group, under an interface or as a formal of its own.
#[test]
fn a_face_handed_on_is_read_by_its_surface() {
    let doc = |makes: &str, call: &str| format!("\
unit mm
use std
use std.solids
interface Seat {{ seat: face }}
component Block() gives (end: Seat) {{
  in std.front {{
    a := point hint((0, 0))
    b := point hint((30, 0))
    c := point hint((0, 20))
    foot := line(a, b)
    bc := line(b, c)
    ca := line(c, a)
    f := face(foot, bc, ca)
  }}
  fix((0, 0)) a
  fix((30, 0)) b
  fix((0, 20)) c
  body := solid(std.solids.Prism(f, from: 0mm, to: 10mm))
  end := {{seat: body.foot}}
}}
{makes}
block := Block()
{call}
");
    let take = |formal: &str, face: &str| format!("component Take({formal}) {{\n  \
        in std.front {{ p := point hint((3, 5)) }}\n  p in boundary({face}.side)\n  \
        std.origin distance(3mm, along: u) p\n}}");
    let inner = take("f: face", "f").replace("Take", "Inner");
    for (makes, call, at) in [
        (take("s: Seat", "s.seat"), "t := Take(block.end)", "t.p"),
        (take("s: face", "s"), "t := Take(block.end.seat)", "t.p"),
        (take("g: group", "g.seat"), "t := Take(block.end)", "t.p"),
        (format!("{inner}\ncomponent Take(s: Seat) {{ inner := Inner(s.seat) }}"),
         "t := Take(block.end)", "t.inner.p"),
        ("q onto s: Seat := q in boundary(s.seat.side)".to_string(),
         "in std.front { p := point hint((3, 5)) }\nstd.origin distance(3mm, along: u) p\np onto block.end", "p"),
    ] {
        let e = solved(&doc(&makes, call));
        let p = e.sketch.point_xy(e.map.ent_named(at).unwrap_or_else(|| panic!("{at}")).i());
        assert!((p.0 - 3.0).abs() < 1e-9 && p.1.abs() < 1e-9, "{at}: {p:?}\n{makes}");
    }
}

/// A number an interface does not declare is none of the formal it types, and a relation reading it
/// is refused, never left out.
#[test]
fn a_number_an_interface_does_not_declare_is_said_where_it_is_read() {
    let doc = |ty: &str, gives: &str| format!("\
unit mm
use std
interface Cone {{ o: point }}
component Gear(pitch: Length) gives ({gives}) {{
  o := fix((0mm, 0mm)) point in std.front
  deep := 2 * pitch
}}
component Trace(gear: {ty}) {{
  c := point hint((4mm, 0mm)) in std.front
  gear.o distance(gear.deep) c
  fix((5mm, 0mm)) c
}}
t := Trace(Gear(pitch: 2mm))
").replace("t := Trace(Gear(pitch: 2mm))", "g := Gear(pitch: 2mm)\nt := Trace(g)");
    said(&doc("Cone", "o: point"), Code::E101,
         &["`gear.deep` reads `deep`, which `Cone` does not declare"], "gear.deep");
    said(&doc("Cone", "o: point, deep: Length"), Code::E101, &["`gear.deep`"], "gear.deep");
    said(&doc("group", "o: point"), Code::E101, &["`deep`, which `Gear` does not give"], "gear.deep");
}

/// A reading's frames and a claim's are read as any other reference.
#[test]
fn a_frame_not_given_is_said_where_a_reading_names_it() {
    let doc = |by: &str| format!("\
unit mm
use std
use std.motion (turns)
component Rotate(ax: line, rate: Scalar) gives (turn: plane) {{
  spin := frame
  spin turns(rate) ax
  turn := frame
  turn turns(rate) ax
}}
in std.front {{ a := line(std.origin, hint((10, 0)))
  fix((10, 0)) a.p2 }}
x := fix((1, 2, 3)) point
part := Rotate(a, rate: 2)
out := point
out coincident({by}, t == 0deg) x
");
    assert!(errors(&doc("under: part.turn")).is_empty(), "{:?}", errors(&doc("under: part.turn")));
    for by in ["under: part.spin", "under: part.turn, seen_from: part.spin"] {
        said(&doc(by), Code::E101, &["`spin`, which `Rotate` does not give"], "part.spin");
    }
}

/// A point traced over two numbers is a surface, and is given as one; over one it is a curve.
#[test]
fn a_surface_traced_in_space_is_given() {
    let doc = |given: &str, over: &str| format!("\
unit mm
use std
component On(o: point, x: line, y: line, z: line, u: Length, v: Length) gives (p: point) {{
  p := point hint((1, 1, 1))
  o distance(u, along: x) p
  o distance(v, along: y) p
  o distance(10mm, along: z) p
}}
component Skin(o: point, x: line, y: line, z: line) gives (skin: {given}) {{
  skin := trace(On(o, x, y, z, u: 1mm, v: 2mm).p over {over})
}}
o := fix((0, 0, 0)) point
ex := fix((1, 0, 0)) point
ey := fix((0, 1, 0)) point
ez := fix((0, 0, 1)) point
lx := line(o, ex)
ly := line(o, ey)
lz := line(o, ez)
s := Skin(o, lx, ly, lz)
q := point hint((3, 4, 10))
q in s.skin
");
    let two = "(u in (0mm, 9mm), v in (0mm, 9mm))";
    assert!(errors(&doc("surface", two)).is_empty(), "{:?}", errors(&doc("surface", two)));
    assert!(errors(&doc("curve", "u in (0mm, 9mm)")).is_empty());
    said(&doc("curve", two), Code::E103, &["`skin` is a surface traced in space", "gives a curve"],
         "skin: curve");
    said(&doc("surface", "u in (0mm, 9mm)"), Code::E103, &["`skin` is a curve", "gives a surface"],
         "skin: surface");
}
