//! **An axis or a line turned round, written in place** (#1897): `-std.x` is the axis through the
//! same line the other way, wherever an axis or a direction is asked for, and `aft := -std.x` names
//! it.  One rule in the reading of a reference (`flatten::opposites`), a derived axis with no
//! unknown and no row (`Sketch::oppose`).  Most of what follows reads a drawing twice, once with the
//! sign and once with the three lines it stands for, and holds the two to one figure.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::program::{elaborate, to_program, Elaborated};
use gcs_core::solid::ApproximationPolicy as Policy;
use gcs_core::space::{dot, norm, sub};
use gcs_core::system::System;

use crate::common::linked::{build, linked_with, solved, solving};
use crate::common::rounds::exported;
use crate::common::{at_path, read, refused};

const HEAD: &str = "unit mm\nuse std\nuse std.solids\nuse std.sets\nuse std.place (seats)\n";

/// `src`, the axis or the line `of` turned round in it: at each `~` the sign and it, and again as a
/// declared axis held the other way along it.
fn both(src: &str, of: &str) -> [Elaborated; 2] {
    let signed = solved(&format!("{HEAD}{}", src.replace('~', &format!("-{of}"))));
    let on = if of == "std.x" { "std.origin" } else { "foot" };
    let long = format!("{HEAD}{}op := axis\nop parallel(sense: opposite) {of}\n{on} in op\n",
                       src.replace('~', "op"));
    [signed, solved(&long)]
}

/// Where each point `src` names stands in `e`.
fn points(e: &Elaborated, names: &[&str]) -> Vec<[f64; 3]> {
    names.iter().map(|n| e.sketch.world_point(at_path(e, n).i())).collect()
}

/// How far solid `name` reaches along the world's axis `k`.
fn across(e: &Elaborated, name: &str, k: usize) -> [f64; 2] {
    let m = e.sketch.evaluated_solid(at_path(e, name).i(), Policy::Report).unwrap().world_mesh();
    m.positions.chunks(3).fold([f64::MAX, f64::MIN], |[lo, hi], p| [lo.min(p[k]), hi.max(p[k])])
}

/// The unknowns and the equations of `sk`.
fn size(sk: &Sketch) -> (usize, usize) {
    let sys = System::new(sk);
    (sys.n_free, sys.n_res)
}

/// `src` read both ways: `names` in one place, each reading held wholly, and the sign with fewer
/// unknowns and equations.
fn one_figure(src: &str, of: &str, names: &[&str]) {
    let [mut signed, mut long] = both(src, of);
    for (n, (p, q)) in names.iter().zip(points(&signed, names).iter().zip(points(&long, names))) {
        assert!(norm(sub(*p, q)) < 1e-7, "`{n}` at {p:?} and {q:?}: {src}");
    }
    for e in [&mut signed, &mut long] {
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!((d.dof, d.over.len()), (0, 0), "{src}");
    }
    let ((n, m), (long_n, long_m)) = (size(&signed.sketch), size(&long.sketch));
    assert!(n < long_n && m < long_m, "{n} unknowns against {long_n}, {m} rows against {long_m}");
}

/// The way axis `e` runs, and the way `line` does.
fn dir(sk: &Sketch, e: EntRef) -> [f64; 3] {
    match e.kind {
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            let d = sub(sk.world_point(l.p2 as usize), sk.world_point(l.p1 as usize));
            d.map(|x| x / norm(d))
        }
        _ => sk.axes[e.i()].d.map(|p| sk.params[p as usize].value),
    }
}

const PEG: &str = "component Peg() \
    gives (c: circle, body: solid) {\n  in std.top { c := circle(center: std.top.origin)\n\
    radius(2mm) c }\n  body := solid(std.solids.Prism(face(c), from: 0mm, to: 9mm))\n}\n\
    a := fix((20mm, 0mm, 0mm)) point\np := Peg()\n";

/// The issue's own four lines: a peg stood on `a` pointing at the origin; the opposite named; a
/// half-space the other way; a length along it.
#[test]
fn it_is_read_where_the_issue_asks_for_it() {
    let e = solved(&format!("{HEAD}{PEG}p seats(turn: 0deg, up: -std.x, east: std.z) a\n"));
    let x = across(&e, "p.body", 0);
    assert!((x[0] - 11.0).abs() < 1e-6 && (x[1] - 20.0).abs() < 1e-6, "{x:?}");

    one_figure("b := fix((0mm, 2mm, 0mm)) point\na := point hint((9, 9, 9))\n\
                b distance(3mm, along: ~) a\nb distance(4mm, along: std.y) a\n\
                b distance(5mm, along: std.z) a\n", "std.x", &["a"]);
    let e = solved(&format!("{HEAD}b := fix((0mm, 2mm, 0mm)) point\naft := -std.x\n\
                             a := point hint((1, 1, 1))\na in aft\n\
                             std.origin distance(3mm, along: aft) a\n"));
    assert!(norm(sub(points(&e, &["a"])[0], [-3.0, 0.0, 0.0])) < 1e-9);

    let e = solved(&format!("{HEAD}s := solid({{ p | p in std.sets.Ball(std.origin, r: 10mm)\n\
        p in std.sets.HalfSpace(std.origin, -std.x, d: 4mm) }})\n"));
    let x = across(&e, "s", 0);
    assert!((x[0] + 4.0).abs() < 1e-6 && x[1] > 9.9, "{x:?}");
}

/// It is what there is, read the other way: no unknown, no equation, whatever reads it and however
/// often, and nothing drawn; the three lines it stands for add nine unknowns.
#[test]
fn it_adds_no_unknown_and_no_equation() {
    let with = |given: &str, more: &str| {
        let e = solved(&format!("{HEAD}{PEG}{more}p seats(turn: 0deg, up: {given}, east: std.z) a\n"));
        (size(&e.sketch), e)
    };
    let (plain, _) = with("std.x", "");
    let (signed, e) = with("-std.x", "");
    let (long, _) = with("op", "op := axis\nop parallel(sense: opposite) std.x\n\
                                std.origin in op\n");
    assert_eq!(signed, plain);
    assert_eq!((long.0 - signed.0, long.1 - signed.1), (9, 9), "{long:?}");
    let opposites: Vec<_> = e.sketch.mirrors.iter().filter(|m| m.opposite).collect();
    assert_eq!(opposites.len(), 1);
    assert!(e.sketch.unseen_of_mirrors().contains(&opposites[0].copy));
}

/// Of a line, a drawn axis, a frame's axis and a plane's normal, as of `std.x`: the way it runs, and
/// the line it runs along.
#[test]
fn of_a_line_a_drawn_axis_a_frames_and_a_normal() {
    let drawn = "foot := fix((1mm, 2mm, 3mm)) point\ntip := fix((4mm, 6mm, 3mm)) point\n\
        l := line(foot, tip)\nax := axis\nax parallel(sense: same) l\nfoot in ax\n\
        f := frame\nfix(origin == (1mm, 2mm, 3mm)) f\nfix(dir == (0, 0, 1)) f.u\n\
        fix(dir == (1, 0, 0)) f.v\n";
    for of in ["l", "ax", "f.u", "f.v", "f.normal"] {
        one_figure(&format!("{drawn}q := point hint((3, 3, 3))\nq in ~\n\
                             foot distance(2mm, along: ~) q\n"), of, &["q"]);
        let e = solved(&format!("{HEAD}{drawn}t := axis\nt parallel(sense: same) -{of}\n\
                                 foot in t\ns := axis\ns parallel(sense: same) {of}\n\
                                 foot in s\n"));
        let way = |n: &str| dir(&e.sketch, at_path(&e, n));
        assert!((dot(way("t"), way("s")) + 1.0).abs() < 1e-9, "-{of} runs {:?}", way("t"));
    }
    // and a line drawn in a plane, read there: its other end first, and the side of it turned round
    let e = solved(&format!("{HEAD}in std.front {{\np := fix((0, 0)) point\nq := fix((4, 0)) point\n\
        l := line(p, q)\nr := -l\ns := fix((4, 0)) point\nt := point hint((1, 1))\nm := line(s, t)\n\
        m parallel(sense: same) -l\ns distance(3mm) t\nk := point\nk coincident r.p1\n\
        n := point hint((1, 1))\np distance(1mm, along: r) n\nn distance(2mm) r\n}}\n"));
    let at = |n: &str| e.sketch.point_xy(at_path(&e, n).i());
    let near = |(x, y): (f64, f64), (a, b): (f64, f64)| (x - a).abs() + (y - b).abs() < 1e-7;
    assert!(near(at("t"), (1.0, 0.0)) && near(at("k"), (4.0, 0.0)), "{:?} {:?}", at("t"), at("k"));
    // (a point left of the line, by its signed distance, is right of it turned round)
    assert!(near(at("n"), (-1.0, -2.0)) || near(at("n"), (-1.0, 2.0)), "{:?}", at("n"));
}

/// `- std.x` is `-std.x`, two signs are none, and a sign before a name given to an opposite turns it
/// back.
#[test]
fn two_signs_are_none() {
    let at = |way: &str| {
        let e = solved(&format!("{HEAD}aft := -std.x\na := point hint((1, 1, 1))\n\
                                 a in {way}\nstd.origin distance(3mm, along: {way}) a\n"));
        points(&e, &["a"])[0][0]
    };
    for (way, x) in [("std.x", 3.0), ("- std.x", -3.0), ("-(std.x)", -3.0), ("-(-std.x)", 3.0),
                     ("- -std.x", 3.0), ("aft", -3.0), ("-aft", 3.0), ("-(-aft)", -3.0)] {
        assert!((at(way) - x).abs() < 1e-9, "{way}: {}", at(way));
    }
    // and is no second name for the axis, as the axis written alone is not
    refused(&format!("{HEAD}same := -(-std.x)\n"), "E103", "gives it no second name", "-(-std.x)");
}

/// Handed to a component as a formal, whichever kind it is, and turned again in its body; an axis
/// of an instance; one its body names; and one an imported module gives.
#[test]
fn through_formals_instances_and_modules() {
    let off = "component Off(o: point, way: axis, seg: line, d: Length) gives (way: axis, back: axis) {\n\
        e := point hint((1, 2, 3))\no distance(d, along: way) e\ne in way\n\
        back := -way\nh := point hint((1, 2, 3))\no distance(d, along: back) h\nh in -way\n\
        i := point hint((1, 2, 3))\no distance(d, along: -seg) i\ni in seg\n}\n";
    let calls = "tip := fix((0mm, 5mm, 0mm)) point\nl := line(std.origin, tip)\n\
        a := Off(std.origin, -std.x, seg: -l, d: 3mm)\nb := Off(std.origin, a.back, -a.way, d: 4mm)\n\
        s := point hint((1, 2, 3))\nstd.origin distance(2mm, along: -a.back) s\ns in -a.back\n";
    let want = |e: &Elaborated, on: &str| {
        let at = points(e, &["a.e", "a.h", "a.i", "b.e", "b.h", "b.i", "s"]);
        let is = [[-3.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 3.0, 0.0], [4.0, 0.0, 0.0],
                  [-4.0, 0.0, 0.0], [-4.0, 0.0, 0.0], [-2.0, 0.0, 0.0]];
        for (k, (p, q)) in at.iter().zip(is).enumerate() {
            assert!(norm(sub(*p, q)) < 1e-7, "{on} {k}: {p:?}, not {q:?}");
        }
    };
    want(&solved(&format!("{HEAD}{off}{calls}")), "here");
    // from a module, by its own names and as its author wrote them
    let module = format!("unit mm\nuse std\n{off}");
    let doc = format!("{HEAD}use away\n{}", calls.replace("Off(", "away.Off("));
    let (p, diags) = linked_with(&doc, &|n| (n == "away").then(|| module.clone()));
    assert!(diags.is_empty(), "{diags:?}");
    want(&solving(elaborate(&p)), "away");
}

/// In a set's body, in a condition asked of a face, in a list a `repeat` runs over and its body, in
/// a group, and about a ring.
#[test]
fn in_sets_conditions_lists_groups_and_rings() {
    let e = solved(&format!("{HEAD}repeat h in [-std.x, std.y, -std.z] as i {{\n\
        e := point hint((1, 2, 3))\nstd.origin distance(3mm + i * 1mm, along: h) e\ne in h\n\
        f := point hint((1, 2, 3))\nstd.origin distance(3mm, along: -h) f\nf in h\n}}\n\
        g := {{ax: -std.y, n: -3}}\ns := point hint((1, 2, 3))\n\
        std.origin distance(-g.n * 1mm, along: g.ax) s\ns in g.ax\n"));
    for (n, q) in [("e[0]", [-3.0, 0.0, 0.0]), ("e[1]", [0.0, 4.0, 0.0]), ("e[2]", [0.0, 0.0, -5.0]),
                   ("f[0]", [3.0, 0.0, 0.0]), ("f[2]", [0.0, 0.0, 3.0]), ("s", [0.0, -3.0, 0.0])] {
        let p = points(&e, &[n])[0];
        assert!(norm(sub(p, q)) < 1e-7, "`{n}` at {p:?}");
    }
    let volume = |body: &str| {
        let e = solved(&format!("{HEAD}{body}"));
        gcs_core::brep::props::volume(&exported(&e, "s"))
    };
    // a ball cut at x >= −4, by a bound in its body
    let cap = volume("s := solid({ p | p in std.sets.Ball(std.origin, r: 10mm)\n\
        std.origin distance(<= 4mm, along: -std.x) p })\n");
    let full = 4.0 / 3.0 * std::f64::consts::PI * 1000.0;
    let off = std::f64::consts::PI * 36.0 * (30.0 - 6.0) / 3.0;
    assert!((cap - (full - off)).abs() < 1e-6 * full, "{cap}");
    // a face lies along an axis whichever way that is turned
    let round = |of: &str| volume(&format!("use std.rounds (round)\nin std.top {{\n\
        c := circle(center: std.top.origin)\nradius(8mm) c\n}}\n\
        s := solid(std.solids.Prism(face(c), from: 0mm, to: 9mm))\n\
        wall := {{ f | f in s.faces; f parallel {of} }}\n\
        ends := {{ f | f in s.faces; f perpendicular {of} }}\nwall round(r: 1mm) ends\n"));
    let whole = std::f64::consts::PI * 64.0 * 9.0;
    assert!(round("std.z") < whole - 1.0);
    for of in ["-std.z", "-(-std.z)"] {
        assert_eq!(round(of).to_bits(), round("std.z").to_bits(), "{of}");
    }
    // copies about it run the other way round
    let copy = |about: &str| {
        let e = solved(&format!("{HEAD}ring 3 about {about} {{\ne := fix((5mm, 0mm, 1mm)) point\n}}\n"));
        points(&e, &["e[1]"])[0]
    };
    let (one, other) = (copy("std.z"), copy("-std.z"));
    assert!((one[1] + other[1]).abs() < 1e-9 && one[1].abs() > 4.0, "{one:?} {other:?}");
}

/// Under a mirrored placement the body's opposites are its own, imaged with it; and one of an image
/// is the image the other way.
#[test]
fn under_a_mirrored_placement() {
    let part = "component Arm() gives (ax: axis, back: axis, root: point, l: line) {\nax := fix(dir == (0.6, 0.8, 0), origin == (1mm, 0mm, 2mm)) axis\n\
        back := -ax\nroot := fix((1mm, 0mm, 2mm)) point\nq := point hint((1, 1, 1))\n\
        q in back\nroot distance(5mm, along: back) q\nl := line(root, q)\n}\n";
    let e = solved(&format!("{HEAD}{part}a := Arm()\nb := Arm() mirrored(front)\n\
        r := point hint((1, 1, 1))\nr in -b.ax\nb.root distance(5mm, along: -b.ax) r\n\
        s := point hint((1, 1, 1))\ns in b.back\nb.root distance(5mm, along: b.back) s\n\
        t := axis\nt parallel(sense: same) -b.l\nb.root in t\n"));
    let at = points(&e, &["a.q", "r", "s"]);
    assert!(norm(sub(at[0], [-2.0, -4.0, 2.0])) < 1e-7, "{at:?}");
    for p in &at[1..] {
        assert!(norm(sub(*p, [-2.0, 4.0, 2.0])) < 1e-7, "{at:?}");
    }
    let t = dir(&e.sketch, at_path(&e, "t"));
    assert!(norm(sub(t, [0.6, -0.8, 0.0])) < 1e-7, "{t:?}");
}

/// With every word that reads an axis: `parallel(sense:)`, `coincident(sense:)`, `up:`, `east:`,
/// `along:`, and a turn `about:` it, whose sense turns round with it.
#[test]
fn every_word_reads_it() {
    let line = "o := fix((0mm, 0mm, 0mm)) point\nq := point hint((1, 2, 3))\nl := line(o, q)\n\
        o distance(5mm) q\n";
    for said in ["l parallel(sense: same) ~", "l parallel(sense: opposite) ~",
                 "~ parallel(sense: same) l", "l coincident(sense: same) ~"] {
        one_figure(&format!("{line}{said}\n"), "std.x", &["q"]);
    }
    one_figure(&format!("{line}l perpendicular std.y\nl angle(30deg, about: std.y) ~\n"), "std.x",
               &["q"]);
    // in a plane, and a point in it, where it is the first word of its statement too
    let flat = |said: &str| {
        let e = solved(&format!("{HEAD}{line}{said}\nr := point hint((3, 1, 2))\nr in -l\n\
                                 o distance(7mm) r\n"));
        points(&e, &["q", "r"])
    };
    let (one, other) = (flat("l in std.top"), flat("-l in std.top"));
    assert!(one[0][2].abs() < 1e-7, "in the plane: {one:?}");
    assert!(one.iter().zip(&other).all(|(a, b)| norm(sub(*a, *b)) < 1e-7), "{one:?} {other:?}");
    let turned = |about: &str| {
        let e = solved(&format!("{HEAD}{line}l perpendicular std.x\n\
                                 std.y angle(30deg, about: {about}) l\n"));
        points(&e, &["q"])[0]
    };
    let (one, other) = (turned("std.x"), turned("-std.x"));
    let half = 2.5;
    assert!((one[2] - half).abs() < 1e-7 && (other[2] + half).abs() < 1e-7, "{one:?} {other:?}");
    // a seat, by each of its two directions
    let part = "component P() {\nk := point hint((1, 2, 3))\n\
        std.origin distance(1mm, along: std.x) k\nstd.origin distance(2mm, along: std.y) k\n\
        std.origin distance(3mm, along: std.z) k\n}\nw := P()\n\
        a := fix((20mm, 0mm, 0mm)) point\n";
    one_figure(&format!("{part}w seats(turn: 20deg, up: ~, east: std.z) a\n"), "std.x", &["w.k"]);
    one_figure(&format!("{part}w seats(turn: 20deg, up: std.z, east: ~) a\n"), "std.x", &["w.k"]);
    // and where a direction is seeded
    let e = build(&format!("{HEAD}t := plane(u: hint(dir: -std.z), v: std.y)\n"));
    assert!(e.ok(), "{:?}", e.diags);
    assert!(norm(sub(dir(&e.sketch, at_path(&e, "t.u")), [0.0, 0.0, -1.0])) < 1e-9);
}

/// A solid turned about it is the same solid, and one over half a turn is on its other side.
#[test]
fn a_revolution_about_it_turns_the_other_way() {
    let half = |about: &str| {
        let e = solved(&format!("{HEAD}in std.front {{\na := fix((0, 0)) point\nb := fix((9, 0)) point\n\
            l := line(a, b)\nc := fix((2, 2)) point\nd := fix((6, 2)) point\ne := fix((6, 5)) point\n\
            f := fix((2, 5)) point\ncd := line(c, d)\nde := line(d, e)\n\
            ef := line(e, f)\nfc := line(f, c)\nk := face(cd, de, ef, fc)\n}}\n\
            s := solid(std.solids.Revolution(k, about: {about}, from: 0deg, to: 90deg))\n"));
        across(&e, "s", 1)
    };
    let (one, other) = (half("l"), half("-l"));
    assert!((one[0] + other[1]).abs() < 1e-9 && (one[1] + other[0]).abs() < 1e-9
            && one[1] - one[0] > 4.0, "{one:?} {other:?}");
}

/// A name that is a number in one scope and an axis in another is each where it is read: a number's
/// sign is the number's, as it was.
#[test]
fn a_name_that_is_a_number_here_and_an_axis_there() {
    let e = solved(&format!("{HEAD}component Along(w: axis, d: Length) gives (p: point) {{\n\
        p := point hint((1, 1, 1))\np in -w\nstd.origin distance(d, along: -w) p\n}}\n\
        component By(w: Length) {{\nn := -w\nm := {{x: -w}}\np := point hint((1, 1, 1))\n\
        p in std.x\nstd.origin distance(-n - 2 * m.x + -w, along: std.x) p\n}}\n\
        w := 7mm\nneg := -w\na := Along(-std.x, d: w)\nb := By(w: -neg)\nc := Along(w: std.x, d: -w)\n\
        repeat i in [-w, 2mm] {{\nq := point hint((1, 1, 1))\nq in std.x\n\
        std.origin distance(i, along: std.x) q\n}}\n"));
    for (n, x) in [("a.p", 7.0), ("b.p", 14.0), ("c.p", 7.0), ("q[0]", -7.0), ("q[1]", 2.0)] {
        let p = points(&e, &[n])[0];
        assert!((p[0] - x).abs() < 1e-7, "`{n}` at {p:?}");
    }
    assert_eq!(e.sketch.mirrors.iter().filter(|m| m.opposite).count(), 1);
}

/// A curve's body, compiled apart from the drawing, reads a line it is written over turned round.
#[test]
fn a_curves_body_reads_it() {
    let at = |along: &str, named: &str| {
        let seed = if along == "l" { 3 } else { -3 };
        let e = read(&format!("use std\ncomponent Run(o: point, l: line, t: Length) gives (p: point) {{\n{named}\n\
            p := point hint((t, 1))\no distance(t, along: {along}) p\np distance(2) l\n}}\n\
            in std.front {{\no := fix((0, 0)) point\nx := fix((10, 0)) point\nl := line(o, x)\n\
            q := point hint(({seed}, 2))\n}}\nf := trace(Run(o, l).p over t in (0, 9))\n\
            q in f\no distance(3) q\n"));
        let sk = crate::common::solved(&e);
        sk.point_xy(at_path(&e, "q").i())
    };
    let plain = at("l", "");
    assert!(plain.0 > 2.0, "{plain:?}");
    for (along, named) in [("-l", ""), ("back", "back := -l")] {
        let turned = at(along, named);
        assert!((turned.0 + plain.0).abs() < 1e-7, "{along}: {turned:?}");
    }
}

/// Before what has no direction it is refused in a sentence, at the sign, where it is read and where
/// it is named; and a name that is nothing is said to be none.
#[test]
fn before_what_has_no_direction_it_is_refused() {
    let have = format!("{HEAD}p := fix((1mm, 0mm, 0mm)) point\nin std.top {{\n\
        c := circle(center: std.top.origin)\nradius(2mm) c\n}}\n");
    for of in ["p", "c", "std.top", "std.origin", "c.center"] {
        let said = format!("`-{of}` turns `{of}` round, which is neither an axis nor a line");
        for doc in [format!("g := {{ax: -{of}}}\n"),
                    format!("repeat h in [-{of}, std.x] {{\nq := point\nq in h\n}}\n"),
                    format!("std.origin distance(3mm, along: -{of}) p\n"),
                    format!("t := axis\nt parallel(sense: same) -{of}\n"),
                    format!("back := -{of}\n"),
                    format!("back := -{of}\nstd.origin distance(3mm, along: back) p\n"),
                    format!("s := solid({{ q | q in std.sets.Ball(std.origin, r: 9mm)\n\
                             q in std.sets.HalfSpace(std.origin, -{of}, d: 4mm) }})\n")] {
            refused(&format!("{have}{doc}"), "E040", &said, &format!("-{of}"));
            // and nothing else is said of it
            assert_eq!(build(&format!("{have}{doc}")).errors().count(), 1, "{doc}");
        }
    }
    refused(&format!("{have}back := -nope\n"), "E101", "no such entity: `nope`", "-nope");
    refused(&format!("{have}w := 5mm\ns := solid(std.sets.HalfSpace(std.origin, -w, d: 4mm))\n"),
            "E103", "is a number", "-w");
}

/// A drawing lifted back to source says it with its sign, and through its JSON keeps it.
#[test]
fn it_is_lifted_and_kept() {
    let e = solved(&format!("{HEAD}a := point hint((1, 1, 1))\na in -std.x\n\
                             std.origin distance(3mm, along: -std.x) a\n"));
    let back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).unwrap();
    assert_eq!(back.mirrors, e.sketch.mirrors);
    assert_eq!(size(&back), size(&e.sketch));
    let mut lifted = to_program(&e.sketch);
    let text = gcs_core::syntax::render_flat(&mut lifted).unwrap().to_string();
    assert!(text.contains("along: -"), "{text}");
    let again = solved(&text);
    let at = |e: &Elaborated| (0..e.sketch.points.len()).map(|p| e.sketch.world_point(p)[0])
        .fold(0.0, f64::min);
    assert!((at(&again) + 3.0).abs() < 1e-7, "{text}");
}

/// A line deleted takes what reads it turned round with it, its opposite's name among them.
#[test]
fn deleting_a_line_takes_what_reads_it_turned_round() {
    let src = "unit mm\nuse std\nin std.front {\n  p := fix((0, 0)) point\n  q := fix((4, 0)) point\n  \
        l := line(p, q)\n  r := -l\n  n := point hint((1, 1))\n  p distance(1mm, along: -l) n\n}\n";
    let (doc, errs, linked) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty() && linked.is_empty(), "{errs:?}");
    let e = elaborate(&doc);
    assert!(e.ok(), "{:?}", e.diags);
    let d = gcs_core::edit::remove(&e, &doc, &e.sketch, &[at_path(&e, "l")], &[]);
    assert!(d.refused.is_none(), "{:?}", d.refused);
    assert!(!d.text.contains("-l") && d.text.contains("n := point"), "{}", d.text);
    let back = build(&d.text);
    assert!(back.ok(), "{:?}\n{}", back.diags, d.text);
}
