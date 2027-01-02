//! One cause, said once (#572): a body that cannot be built is refused at the operand that cannot
//! be, and each statement built on it says once that it is not built (N080), pointing back at the
//! refusal — never once per piece of a region a round made, nor inside the word `std` defines.
use gcs_core::program::{self, Code, Diag, Severity};
use gcs_core::solve::{solve, SolveOpts};

/// A slot drafted 8° over 16 mm: each end's half circle (r 2) is drawn smaller than the draft's
/// 2.25 mm inset, so the draft takes it to nothing.  The body has one bad operand; `rounds` of
/// its two rounds follow.
fn slot(rounds: usize) -> String {
    let mut src = String::from("\
unit mm
use std
use std.place (horizontal)
use std.solids
use std.rounds (round)
in std.top {
  c0 := point
  c1 := point
  fix((0, 0)) c0
  fix((20, 0)) c1
  s0 := point hint((0, -2))
  s1 := point hint((20, -2))
  s2 := point hint((20, 2))
  s3 := point hint((0, 2))
  outline := (lower := line(s0, s1)) -> tangent (east := arc(center: c1)) ->
             tangent (upper := line(s2, s3)) -> tangent (west := arc(center: c0)) -> close
  radius(2mm) east
  radius(2mm) west
  horizontal lower
}
slot := solid(std.solids.Drafted(outline, from: -16mm, to: 0mm, draft: 8deg))
body := solid(slot)
");
    for cap in ["far", "near"].into_iter().take(rounds) {
        src.push_str(&format!("body.slot.{cap} round(r: 0.5mm) body.slot\n"));
    }
    src
}

/// The document's diagnostics of its solids, each with its line, solved first.
fn said(src: &str) -> (Vec<Diag>, Vec<u32>) {
    said_of(crate::common::build(src))
}

/// `said`, of a document elaborated.
fn said_of(mut e: program::Elaborated) -> (Vec<Diag>, Vec<u32>) {
    solve(&mut e.sketch, SolveOpts::default());
    let diags = program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    let lines = diags.iter().map(|d| d.at(e.text()).0).collect();
    (diags, lines)
}

#[test]
fn an_unbuildable_operand_is_said_once_and_each_round_on_it_once() {
    for rounds in 0..=2 {
        let (diags, lines) = said(&slot(rounds));
        assert_eq!(diags.len(), 1 + rounds, "{rounds} rounds: {diags:#?}");
        // the operand's own words, where the operand is
        let root = &diags[0];
        assert_eq!((root.code, lines[0]), (Code::E080, 21), "{root:?}");
        assert!(root.message.starts_with("`slot`: a draft of `8deg` takes the side"), "{root:?}");
        // each round once, at its own line, pointing back at the operand
        for (k, d) in diags.iter().enumerate().skip(1) {
            let at = (d.code, d.severity(), lines[k]);
            assert_eq!(at, (Code::N080, Severity::Note, 22 + k as u32));
            assert_eq!(d.cause, Some(root.span), "{d:?}");
            assert_eq!(d.message, "not built: it is built on `body`, made of `slot` (21:1), which \
                could not be built");
        }
    }
}

/// **…and so is a round of a body others are built on** (#387): a round too large for the wall it
/// rolls on, refused only as the body it rounds is built, is said once at its own statement, by
/// the faces it is where they meet; and each round of the body that one is unioned into says it is
/// not built, pointing back — where every one of them said it, and the round that failed nothing.
#[test]
fn a_round_refused_in_a_body_unioned_later_is_said_at_that_round() {
    let src = "\
unit mm
use std
use std.solids (union)
use std.rounds (round)
in std.top {
  a := point
  b := point
  c := point
  d := point
  fix((0, 0)) a
  fix((10, 0)) b
  fix((10, 10)) c
  fix((0, 10)) d
  outline := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
}
ear := solid(std.solids.Prism(face(outline), from: 0mm, to: 5mm))
base := solid(std.solids.Prism(face(outline), from: -5mm, to: 0mm))
cradle := solid()
ear union cradle
cradle.ear.ab round(r: 8mm) cradle.ear.far
keeper := solid()
cradle union keeper
base union keeper
keeper.base.ab round(r: 1mm) keeper.base.bc
keeper.base.bc round(r: 1mm) keeper.base.cd
";
    let (diags, lines) = said(src);
    assert_eq!(lines, [20, 24, 25], "{diags:#?}");
    let root = &diags[0];
    assert_eq!(root.code, Code::E080, "{root:?}");
    assert!(root.message.starts_with("`taken[0][0]` (where `cradle.ear.ab` and `cradle.ear.far` meet): \
        its ball, of radius 8mm, is larger than "), "{root:?}");
    for d in &diags[1..] {
        assert_eq!((d.code, d.cause), (Code::N080, Some(root.span)), "{d:?}");
        assert!(d.message.starts_with("not built: it is built on ") && d.message.contains("(20:1)"), "{d:?}");
    }
}

/// **…and so is a round straight over the operand** (#962): rounded where it is written, the slot
/// is a body and its prism a stock split off it under its name, so the prism's own refusal
/// (`` `slot`: … ``) named the body built on it, the body's rounds built on the body, and nothing
/// was a root: every piece of the round said the draft again.  Now the slot says it once, at its
/// statement — which says nothing more of the body it is — and the round that it is not built.
#[test]
fn a_round_straight_over_an_unbuildable_operand_is_said_once() {
    let src = format!("{}slot.far round(r: 0.5mm) slot\n", slot(0));
    let (diags, lines) = said(&src);
    assert_eq!(diags.len(), 2, "{diags:#?}");
    assert_eq!((diags[0].code, lines[0]), (Code::E080, 21), "{diags:#?}");
    assert!(diags[0].message.starts_with("`slot`: a draft of `8deg` takes the side"), "{diags:#?}");
    assert_eq!((diags[1].code, lines[1]), (Code::N080, 23), "{diags:#?}");
    assert_eq!(diags[1].cause, Some(diags[0].span));
}

#[test]
fn no_piece_of_a_region_is_a_diagnostic() {
    let (diags, _) = said(&slot(2));
    // a round's pieces, `taken` and `filled` under their generated paths, are never named
    for d in &diags {
        assert!(!d.message.contains('#') && !d.message.contains("taken")
            && !d.message.contains("filled"), "{d:?}");
    }
}

/// **A refusal names what the document reads, where the document made it** (#948): a key a
/// block made is said by its path (`#71.u0.#7.1.taken.round` is `taken[1].round`), an issue's
/// number is left alone; a name two rounds' pieces both go by places neither, so a refusal of one
/// of them names it by its key (`Sketch::solid_said`), which places it; and the bullnose's root
/// chamfered, its boss stood over the bullnose off the seam and the flat crossing the seam off its
/// section, refused in an export after another chamfer over the slab, is said at the root's own
/// statement in its own words, no key left in them.
#[test]
fn a_refusal_is_said_at_its_round_by_the_names_the_document_reads() {
    use gcs_core::vocab::public_words;
    assert_eq!(public_words("`#71.u0.#7.1.taken.round` with `b1.post.rim` (#218): #3.0.cut"),
               "`taken[1].round` with `b1.post.rim` (#218): cut[0]");
    // a key inside a path is a copy's too, and a message is published through the same words
    assert_eq!(public_words("`p.#7.1.peg` and `#7.1.peg.far`"), "`p.peg[1]` and `peg[1].far`");
    // a named round's piece goes by the round's name, a family's number and a set's surface by the
    // words that wrote them
    assert_eq!(public_words("`v.rim#17.0.#7.0.#9.1.taken` rim#17.0.filled.round rim#17.1.taken"),
               "`v.rim.taken[0][1]` rim.filled.round rim[1].taken");
    assert_eq!(public_words("(1 - #f0.s) * 2mm in plate.far#surface"), "(1 - s) * 2mm in plate.far.surface");
    assert_eq!(public_words("part.one.#f0.s * #7.1.peg.#f12.s"), "part.one.s * peg[1].s");
    assert_eq!(public_words("`#s382` states 2 numbers"), "the set written here states 2 numbers");
    assert_eq!(public_words("`#s166[0]` states 2 numbers"), "the set written here states 2 numbers");
    assert_eq!(public_words("`h.#s1` lies in `h.#i2`, `h.#s1` being a ball"),
        "the set written here lies in another set written in place, the set written here being a ball");
    // faces a file gives, which no path reaches, are counted by the body they are of
    let faces = ["part.b.#given10", "part.b.#given6", "part.a.near", "part.b.#given6", "c.#given0"];
    assert_eq!(gcs_core::vocab::faces_quoted(&faces),
               ["2 faces of `part.b`", "`part.a.near`", "a face of `c`"]);
    let no_key = "a key `#12` is none, nor is #4's";
    assert_eq!(public_words(no_key), no_key);
    let src = include_str!("../../examples/rounds/bullnose.sv")
        .replace("fix((0, 0)) q", "fix((0, 2)) q")
        .replace("use std.rounds (round)", "use std.rounds (chamfer)")
        .replace("part.boss round(r: 1mm) part.slab",
                 "part.slab.cd chamfer(d: 1mm) part.slab\npart.boss chamfer(d: 1mm) part.slab");
    let mut e = crate::common::build(&src);
    solve(&mut e.sketch, SolveOpts::default());
    let sk = &e.sketch;
    let line = |span: gcs_core::syntax::Span| {
        let (l, _) = gcs_core::syntax::line_col(e.program.text(), span.lo);
        src.lines().nth(l as usize - 1).map(str::trim).unwrap_or_default().to_string()
    };
    // a name both rounds' pieces go by: placed by neither, each placed by its key at its round
    let at = |i: usize| {
        let by_key = format!("`{}`: refused", sk.solids[i].name);
        program::refusal_site(sk, &e.map, &e.program, &by_key).map(|(span, _)| line(span))
    };
    let names: Vec<String> = (0..sk.solids.len()).map(|i| sk.solid_name(i)).collect();
    let shared = (0..names.len()).find(|&i| names[i].contains('[')
        && (0..names.len()).any(|j| j != i && names[j] == names[i] && at(j) != at(i)))
        .unwrap_or_else(|| panic!("a piece's name both rounds make: {names:?}"));
    assert_eq!(sk.solid_said(shared), sk.solids[shared].name);
    assert_eq!(sk.solid_said(0), "slab", "a name one solid goes by is said");
    let by_name = format!("`{}`: refused", names[shared]);
    assert!(program::refusal_site(sk, &e.map, &e.program, &by_name).is_none(), "{by_name}");
    let by_key = format!("`{}`: refused", sk.solid_said(shared));
    let (span, _) = program::refusal_site(sk, &e.map, &e.program, &by_key).expect("placed");
    assert!(line(span).contains(" chamfer(d: 1mm) "), "{}", line(span));
    // the export's refusal, at the root's chamfer, in its own words
    use gcs_core::brep::{export, sweep::Say};
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let part = e.map.ent_named("part").unwrap().i();
    let why = export::exact(sk, part, None, None, &say).err().expect("refused").message;
    let (span, _, from) = program::refusal_cause(sk, &e.map, &e.program, &why).expect("placed");
    assert_eq!(line(span), "part.boss chamfer(d: 1mm) part.slab", "{why}");
    let words = public_words(&why[from..]);
    assert!(!words.contains('#') && words.contains("crosses their seam"), "{words}");
}

/// A plate 40 × 30 whose south edge stops `gap` short of its corner, the rest of the way a line
/// `stub` from `b` to `b2`; swept 10 deep as `part`, and `rounds` rounds over it after.  At no gap
/// the stub has no length.
fn stubbed(gap: &str, rounds: &[&str]) -> String {
    let mut src = format!("\
unit mm
use std
use std.solids
use std.rounds (round, chamfer)
in std.top {{
  a := point
  b := point
  b2 := point
  c := point
  d := point
  fix((0, 0)) a
  fix((40 - {gap}, 0)) b
  fix((40, 0)) b2
  fix((40, 30)) c
  fix((0, 30)) d
  south := line(a, b)
  stub := line(b, b2)
  east := line(b2, c)
  north := line(c, d)
  west := line(d, a)
  outline := face(south, stub, east, north, west)
}}
part := solid(std.solids.Prism(outline, from: 0mm, to: 10mm))
");
    for r in rounds {
        src.push_str(r);
        src.push('\n');
    }
    src
}

/// **A face's own fault is the face's, said once at the face** (#962): an edge of a face's outline
/// with no length (here a line whose two points coincide) is a fault of the face, whatever is
/// built of it — said at the face, in its words (the edge, its points, how far apart they are),
/// never as a kernel's `loop 0`; the prism swept from it says only that it is not built, and each
/// round over the prism the same, once each, never once per piece.  A stub of a micron is a face
/// like any other, and the rounds over it are built.
#[test]
fn an_edge_of_no_length_is_said_once_at_its_face() {
    let rounds = ["round(r: 1mm) part", "part.near chamfer(d: 1mm) part"];
    for k in 0..=2 {
        let src = stubbed("0", &rounds[..k]);
        let (diags, lines) = said(&src);
        assert_eq!(diags.len(), 2 + k, "{k} rounds: {diags:#?}");
        let root = &diags[0];
        assert_eq!((root.code, lines[0]), (Code::E080, 21), "{root:?}");
        assert_eq!(root.message, "`outline`'s edge `stub` has no length: it runs from `b` to \
            `b2`, which coincide, so no solid can be made of `outline`");
        for (j, d) in diags.iter().enumerate().skip(1) {
            assert_eq!((d.code, lines[j]), (Code::N080, 22 + j as u32), "{d:?}");
            assert_eq!(d.cause, Some(root.span), "{d:?}");
            assert!(d.message.starts_with("not built: it is built on ") && d.message
                .ends_with("`outline` (21:3), which could not be built"), "{d:?}");
        }
        for d in &diags {
            assert!(!d.message.contains("loop") && !d.message.contains("taken"), "{d:?}");
        }
    }
    // short of nothing, how far apart its points are
    let (diags, _) = said(&stubbed("0.000000001", &[]));
    let m = &diags[0].message;
    assert!(m.contains("it runs from `b` to `b2`, which are ") && m.contains("mm apart"), "{m}");
    // a micron is an edge: the face is swept, its volume the plate's
    let src = stubbed("0.001", &[]);
    let (diags, _) = said(&src);
    assert!(diags.is_empty(), "{diags:#?}");
    let volume = crate::common::gestures::volume(&crate::common::build(&src), "part");
    assert!((volume - 12000.0).abs() < 1e-6, "{volume}");
}

/// **Every way a face bounds no solid is the face's** (#962): a loop crossing itself (`face_polys`'
/// refusal) is said at the face as an edge of no length is, the prism swept from it not built;
/// a face two solids are swept from is said once, each solid not built; and a revolution's face
/// the same.
#[test]
fn a_face_no_solid_is_made_of_is_said_once_for_every_solid_of_it() {
    let crossed = stubbed("0", &[]).replace("fix((40, 30)) c", "fix((0, 30)) c")
        .replace("fix((0, 30)) d", "fix((40, 30)) d")
        .replace("fix((40 - 0, 0)) b", "fix((20, 0)) b");
    let (diags, lines) = said(&crossed);
    assert_eq!((diags[0].code, lines[0]), (Code::E080, 21), "{diags:#?}");
    assert!(diags[0].message.starts_with("no solid can be made of `outline`: "), "{diags:#?}");
    assert_eq!((diags.len(), diags[1].code, lines[1]), (2, Code::N080, 23), "{diags:#?}");
    // swept twice, and turned
    let twice = stubbed("0", &["other := solid(std.solids.Prism(outline, from: 20mm, to: 30mm))",
        "turned := solid(std.solids.Revolution(outline, about: west))"]);
    let (diags, lines) = said(&twice);
    assert_eq!(diags.iter().filter(|d| d.code == Code::E080).count(), 1, "{diags:#?}");
    assert_eq!(diags.len(), 4, "{diags:#?}");
    assert_eq!(lines[1..], [23, 24, 25]);
    assert!(diags[1..].iter().all(|d| d.code == Code::N080 && d.cause == Some(diags[0].span)));
}

/// A circle about (5, 0) turned about the line x = 0, its radius `held` by a dimension or left to
/// its hint of 8: either way it crosses the axis, and the turn is refused.
fn straddling(held: bool) -> String {
    format!("unit mm\nuse std\nuse std.solids\nin std.front {{\n  c := point\n  fix((5, 0)) c\n\
        k := circle(center: c) hint(r: 8)\n{}  a0 := point\n  a1 := point\n  fix((0, -20)) a0\n\
        fix((0, 20)) a1\n  ax := line(a0, a1)\n}}\n\
        ring := solid(std.solids.Revolution(face(k), about: ax))\n",
        if held { "  radius(8mm) k\n" } else { "" })
}

/// **A refusal says what the solid is built from that the drawing leaves free** (#996): the
/// numbers of what its term is written over that the solve could still move, each named as the
/// document names it and at the value its hint left it, and the freedom among them — so a near-miss
/// the drawing never meant (a turn's arc whose radius no dimension states, its ends' hints putting
/// it a millionth over the legs it meets) is told as the seeds' and not mistaken for the kernel's.
/// A drawing that holds every number the solid reads is refused in the words alone, and so is an
/// export refused (`program::with_free`, what a front end says of one).
#[test]
fn a_refusal_names_what_the_drawing_leaves_free() {
    let (free, _) = said(&straddling(false));
    let [root] = &free[..] else { panic!("{free:#?}") };
    assert_eq!(root.code, Code::E080);
    assert_eq!(root.message, "`ring`: the revolution axis crosses the profile; what it is built \
        from is not all held by the drawing: `k.r` at 8mm stands where its hint left it (1 degree \
        of freedom), so its shape is the seeds', not the drawing's — state the number meant");
    let (held, _) = said(&straddling(true));
    let [root] = &held[..] else { panic!("{held:#?}") };
    assert_eq!(root.message, "`ring`: the revolution axis crosses the profile");
    for (is_held, says) in [(false, true), (true, false)] {
        let mut e = crate::common::build(&straddling(is_held));
        solve(&mut e.sketch, SolveOpts::default());
        let ring = e.map.ent_named("ring").unwrap().i();
        let words = program::with_free(&e.sketch, &e.map, ring, "refused".to_string());
        assert_eq!(words.contains("`k.r` at 8mm stands where its hint left it"), says, "{words}");
    }
}

/// `said`, of a document linked as `solventc` links it: `module` beside it as `name`.
fn said_with(name: &str, module: &str, src: &str) -> (Vec<Diag>, Vec<u32>) {
    let (prog, linked) =
        crate::common::linked::linked_with(src, &|m| (m == name).then(|| module.to_string()));
    assert!(linked.is_empty(), "{:?}", linked.iter().map(|d| &d.message).collect::<Vec<_>>());
    said_of(program::elaborate(&prog))
}

/// A panel whose face is walked `a, c, b, e`, across itself, swept where the face is written
/// (line 18, column 36); a wall of three of them.
const PANELS: &str = "\
unit in
use std
use std.solids
component Panel(x: Length) gives (body: solid, far: group) {
  in std.top {
    a := point hint((x, 0\"))
    std.top.origin distance(x, along: u) a
    std.top.origin distance(0\", along: v) a
    b := point hint((x + 1\", 0\"))
    a distance(1\", along: u) b
    b level(v) a
    c := point hint((x + 1\", 1\"))
    b distance(1\", along: v) c
    c level(u) b
    e := point hint((x, 1\"))
    e level(v) c
    e level(u) a
    body := solid(std.solids.Prism(face(a, c, b, e, -> close), from: 0\", to: 1\"))
  }
  far := {it: body.far}
}
component Wall() gives (p: group) {
  p := Panel(x: 0\")
  q := Panel(x: 3\")
  r := Panel(x: 6\")
}
";

/// **A face a module writes is said by its line and its copy** (#1056): a face crossing itself in
/// a component of a module, used three times through another, is said at the document's statement
/// that used the module — and names the module's line the face is written on and, the face being
/// written inside the solid's term and named nowhere, the solid swept from it by its path, so each
/// copy is told from the others.  A refusal in a solid's own words that a module writes names its
/// line the same way.
#[test]
fn a_face_a_module_writes_is_said_by_its_line_and_its_copy() {
    let (diags, lines) =
        said_with("inner", PANELS, "unit in\nuse std\nuse inner\nw := inner.Wall()\n");
    assert_eq!(diags.len(), 3, "{diags:#?}");
    for (d, copy) in diags.iter().zip(["p", "q", "r"]) {
        assert_eq!(d.code, Code::E080, "{d:?}");
        assert!(d.message.starts_with(&format!(
            "inner:18:36: no solid can be made of the face of `w.{copy}.body`: ")), "{d:?}");
    }
    assert_eq!(lines, [4, 4, 4]);
    // the same panel in the document is said at its face, which needs no line of a module
    let own = PANELS.replace("component Wall()", "w := Wall()\ncomponent Wall()");
    let (diags, lines) = said(&own);
    assert_eq!(diags.len(), 3, "{diags:#?}");
    assert_eq!(lines, [18, 18, 18]);
    assert!(diags[0].message.starts_with("no solid can be made of the face of `w.p.body`: "),
            "{diags:#?}");
    // and a round over a solid swept from it calls it so, never by its key
    let rounds = own.replace("use std.solids\n", "use std.solids\nuse std.rounds (round)\n");
    let (diags, lines) = said(&format!("{rounds}w.p.far.it round(r: 0.1\") w.p.body\n"));
    assert_eq!((diags.len(), diags[3].code, lines[3]), (4, Code::N080, 29), "{diags:#?}");
    assert_eq!(diags[3].message, "not built: it is built on the face of `w.p.body` (19:36), which \
        could not be built");
    // a solid refused in its own words, a module's: its line, where the document used it
    let slot = slot(0);
    let body = slot.split_once("use std.rounds (round)\n").unwrap().1;
    let module = format!("unit mm\nuse std\nuse std.solids\ncomponent Slot() {{\n{body}}}\n");
    let (diags, lines) =
        said_with("slots", &module, "unit mm\nuse std\nuse slots\ns := slots.Slot()\n");
    assert_eq!((diags.len(), lines[0]), (1, 4), "{diags:#?}");
    assert!(diags[0].message.starts_with("slots:20:1: `s.slot`: a draft of `8deg` takes the side"),
            "{diags:#?}");
}

/// **A set of faces refused is said where it is, and not by a set read at a point of it** (`some q in
/// ends`), which has no point to read for that alone.
#[test]
fn what_is_read_at_a_point_of_refused_faces_says_nothing_more() {
    let of = |cond: &str| {
        let e = crate::common::linked::build(&format!("unit mm\nuse std\nuse std.solids\nin std.top {{\n  a := point\n  \
            b := point\n  c := point\n  fix((0, 0)) a\n  fix((20, 0)) b\n  fix((0, 20)) c\n  s := line(a, b)\n  \
            t := line(b, c)\n  u := line(c, a)\n}}\nconstruction block := solid(std.solids.Prism(face(s, t, u), from: 0mm, to: 5mm))\n\
            ends := {{ a | a in block.faces; {cond} }}\n\
            near := solid({{ p | p in block; some q in ends: p distance(<= 0.5mm) q }})\n"));
        e.diags.iter().map(|d| d.code.as_str()).collect::<Vec<_>>()
    };
    assert!(of("area(a) >= 200mm^2").is_empty(), "{:?}", of("area(a) >= 200mm^2"));
    assert_eq!(of("area(a) >= 200mm"), ["E103"]);
    assert_eq!(of("area(a) >= 2000mm^2"), ["W116", "E080"]);
}
