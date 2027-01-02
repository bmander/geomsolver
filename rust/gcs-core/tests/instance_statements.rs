//! **A statement outside a component changes the instance it is said of, and no other** (#1948):
//! solids of one binding are one evaluation placed (#566) only while the whole drawing leaves them
//! made alike (`Sketch::alike`).  `one.boss union one.body` joins `one`'s solid to another of its
//! own, so nothing foreign is reached; `two.body` is the plate its definition makes all the same.
//! Every number here is a sum of boxes, and every reader of a solid is asked for it.
use gcs_core::brep::{export, props, step_read, sweep::Say};
use gcs_core::model::{objects, Sketch};
use gcs_core::solid::{ApproximationPolicy::Report, EvaluatedSolid};

use crate::common::{counted, read_solved, solid_named};

const USE: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.rounds (round, chamfer)\n\
    use std.sets\nuse std.measures (volume)\n";

/// A square of half width `w` about the origin of the plane it is drawn in, its path `n`.
fn square(n: &str, w: f64) -> String {
    format!("{n} := step(u: {0}mm, v: {0}mm) ({n}a := line) -> step(u: {w}mm) ({n}b := line) ->\n\
        step(v: {w}mm) ({n}c := line) -> step(u: {0}mm) ({n}d := line) -> close\n", -w)
}

/// A plate 20 square and 5 thick, a boss of its outline standing 4 on it, and a pin 4 square right
/// through both; `more` in the component's body.
fn part(more: &str) -> String {
    format!("{USE}component Part() \
        gives (a: solid, boss: solid, pin: solid, body: solid, on: group{}) {{\nin std.front {{\n{}{}}}\n\
        construction a := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n\
        construction boss := solid(std.solids.Prism(face(p), from: 5mm, to: 9mm))\n\
        construction pin := solid(std.solids.Prism(face(t), from: -3mm, to: 20mm))\n\
        body := solid(a)\non := {{far: body.a.far, side: body.a.pa}}\n{more}}}\n", if more.contains("hole :=") { ", hole: solid" } else { "" },
        square("p", 10.0), square("t", 2.0))
}

const PLATE: f64 = 2000.0;
const BOSS: f64 = 1600.0;
/// The pin within the plate.
const PIN: f64 = 80.0;

/// Each of `calls` in a frame of its own, standing apart and turned unalike.
fn stood(calls: &[(&str, &str)]) -> String {
    const FRAMES: [(&str, &str, &str); 3] = [("0, 1, 0", "0, 0, 1", "10, 20, 30"),
        ("0, 0, 1", "1, 0, 0", "-40, 5, 12"), ("1, 0, 0", "0, 1, 0", "90, 5, 12")];
    calls.iter().zip(FRAMES).enumerate().map(|(k, ((n, call), (u, v, o)))| format!(
        "in (f{k} := frame) {{ {n} := {call} }}\nfix(dir == ({u})) f{k}.u\nfix(dir == ({v})) f{k}.v\n\
         fix(origin == ({o})) f{k}\n")).collect()
}

fn two() -> String { stood(&[("one", "Part()"), ("two", "Part()")]) }
fn three() -> String { stood(&[("one", "Part()"), ("two", "Part()"), ("three", "Part()")]) }

/// The drawing with nothing remembered, so a reader asked is a reader that builds.
fn afresh(sk: &Sketch) -> Sketch {
    let s = sk.clone();
    s.caches.clear();
    s
}

fn quiet() -> Say<'static> { Say { stage: &|_| {}, mark: &|_| {} } }

/// The volume of solid `i`'s glTF, in mm³: its triangles as the file holds them.
fn gltf(sk: &Sketch, i: usize) -> f64 {
    let b = gcs_core::gltf::checked_glb(sk, &[i], Report).unwrap();
    let json = u32::from_le_bytes(b[12..16].try_into().unwrap()) as usize;
    let doc = gcs_core::json::parse(std::str::from_utf8(&b[20..20 + json]).unwrap()).unwrap();
    let n = doc.get("bufferViews").unwrap().arr()[0].get("byteLength").unwrap().as_i64() as usize;
    let p: Vec<f64> = b[28 + json..28 + json + n].chunks(4)
        .map(|c| f32::from_le_bytes(c.try_into().unwrap()) as f64 * 1e3).collect();
    p.chunks(9).map(|t| (t[0] * (t[4] * t[8] - t[5] * t[7]) - t[1] * (t[3] * t[8] - t[5] * t[6])
        + t[2] * (t[3] * t[7] - t[4] * t[6])) / 6.0).sum()
}

/// The drawing as a page holds it: every object built elsewhere, a job a binding, and supplied.
fn page(sk: &Sketch) -> Sketch {
    let page = afresh(sk);
    page.supply_objects(true);
    for j in page.object_jobs() {
        let mut b = export::Builder::new(&afresh(sk), j.solid).unwrap_or_else(|r| panic!("{}", r.message));
        while !b.step().unwrap_or_else(|r| panic!("{}", r.message)) {}
        assert!(page.supply_object(j.solid, b.display().unwrap().clone()).unwrap());
    }
    page
}

/// Where `s` stands.
fn place(s: &EvaluatedSolid) -> [f64; 6] {
    let b = s.world_bounds();
    std::array::from_fn(|k| if k < 3 { b.lo[k] } else { b.hi[k - 3] })
}

fn near(a: &[f64], b: &[f64]) -> bool { a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5) }

/// Every object `text` draws that `want` names has the volume it gives and stands where its own
/// evaluation does, its binding unread, to every reader: the evaluation, in either order of asking,
/// the exact B-rep, the page's supplied build, the glTF, `--step`, `--step-assembly` and the cut list.
fn holds(text: &str, want: &[(&str, f64)]) -> Sketch {
    let (e, sk) = read_solved(text);
    let at: Vec<(usize, &str, f64)> = want.iter().map(|&(n, v)| (solid_named(&e, n), n, v)).collect();
    let is = |by: &str, n: &str, got: f64, v: f64| {
        assert!((got - v).abs() < 1e-4 * v, "`{n}` is {got} by {by}, and {v}\n{text}");
    };
    let mut own = afresh(&sk);
    for s in &mut own.solids {
        // (a mirrored instance's binding is what says it is reflected)
        if s.binding.as_ref().is_some_and(|b| b.mirror.is_none()) { s.binding = None; }
    }
    let (on, back, paged) = (afresh(&sk), afresh(&sk), page(&sk));
    for &(i, n, v) in at.iter().rev() {
        is("its evaluation, the last first", n, back.evaluated_solid(i, Report).unwrap().volume(), v);
    }
    let objs = objects(&sk);
    let a = export::assembly(&afresh(&sk), &objs, "x", None, &|_| None, &quiet(), &mut |_, _| {})
        .unwrap_or_else(|(_, r)| panic!("{}", r.message));
    let file = export::assembly_step(&a, "x", None, &quiet()).unwrap_or_else(|r| panic!("{}", r.message));
    let file = step_read::assembly(&file).unwrap();
    let rows = gcs_core::stock::rows(&afresh(&sk), &objs).unwrap();
    for &(i, n, v) in &at {
        let (x, alone) = (on.evaluated_solid(i, Report).unwrap(), own.evaluated_solid(i, Report).unwrap());
        is("its evaluation", n, x.volume(), v);
        is("its evaluation alone", n, alone.volume(), v);
        assert!(near(&place(&x), &place(&alone)), "`{n}` stands elsewhere\n{text}");
        is("its exact B-rep", n, props::volume(&afresh(&sk).exact_solid(i).unwrap().brep), v);
        // (what another solid is made of is no object: no job, no part and no row)
        if !objs.contains(&i) { continue }
        let shown = paged.evaluated_solid(i, Report).unwrap();
        is("the page", n, shown.volume(), v);
        assert!(near(&place(&shown), &place(&alone)), "`{n}` stands elsewhere on the page\n{text}");
        is("its glTF", n, gltf(&afresh(&sk), i), v);
        let step = export::exact(&afresh(&sk), i, None, None, &quiet()).unwrap_or_else(|r| panic!("{}", r.message));
        is("its STEP", n, props::volume(&step.solid), v);
        // (one of two lumps is two solids of the file, under one name)
        let (mut w, mut b) = (0.0, [f64::MAX, f64::MAX, f64::MAX, f64::MIN, f64::MIN, f64::MIN]);
        for c in file.components.iter().filter(|c| c.name == n) {
            let part = file.parts[c.part].brep.placed(&c.motion).unwrap();
            let (lo, hi) = part.edge_bounds();
            w += props::volume(&part);
            b = std::array::from_fn(|k| if k < 3 { b[k].min(lo[k]) } else { b[k].max(hi[k - 3]) });
        }
        is("the assembly", n, w, v);
        assert!(near(&b, &place(&alone)), "`{n}` stands elsewhere in the assembly\n{text}");
        // the cut list's row is a box of its size
        let row = rows.iter().find(|r| r.solids.iter().flatten().any(|&j| j == i)).unwrap();
        let mut size: Vec<f64> = (0..3).map(|k| place(&alone)[k + 3] - place(&alone)[k]).collect();
        size.sort_by(|a, b| b.total_cmp(a));
        assert!(near(&row.stock.size, &size), "`{n}` is cut from {:?}, and is {size:?}\n{text}", row.stock.size);
    }
    sk
}

/// Which solid each of `names` is placed from: its own where none.
fn placed_from(sk: &Sketch, names: &[&str]) -> Vec<String> {
    names.iter().map(|n| {
        let i = (0..sk.solids.len()).rev().find(|&i| sk.solid_name(i) == *n).unwrap();
        sk.solid_name(sk.bound(i).map_or(i, |b| b.rep))
    }).collect()
}

/// The issue's document: the boss joined to either instance, to both and to neither.
#[test]
fn a_boss_joined_to_one_instance_is_not_the_others() {
    let (one, two_) = ("one.boss union one.body\n", "two.boss union two.body\n");
    let of = |said: &str, a: f64, b: f64| holds(&format!("{}{}{said}", part(""), two()), &[("one.body", a), ("two.body", b)]);
    of(one, PLATE + BOSS, PLATE);
    of(two_, PLATE, PLATE + BOSS);
    // what nothing outside has touched, and what is touched alike, is one evaluation still
    for sk in [of("", PLATE, PLATE), of(&format!("{one}{two_}"), PLATE + BOSS, PLATE + BOSS)] {
        assert_eq!(placed_from(&sk, &["one.body", "two.body"]), ["one.body", "one.body"]);
    }
    of(&format!("{one}two.pin cut two.body\n"), PLATE + BOSS, PLATE - PIN);
}

/// Every word of the body rule, a tool with no end, a tool of the body's own stock, a round and a
/// chamfer, and a set over the body: of a tool of the same instance, of the other, and of neither.
#[test]
fn every_statement_changes_the_instance_it_is_said_of() {
    let hole = "construction hole := solid(std.solids.Through(face(t)))\n\
        low := solid(std.solids.Prism(face(p), from: -9mm, to: -5mm))\nhole cut low\n";
    let round = (1.0 - std::f64::consts::PI / 4.0) * 20.0;
    for (n, o, k) in [("one", "two", 0), ("two", "one", 1)] {
        let of = |more: &str, said: &str, v: f64| {
            let text = format!("{}{}{said}", part(more), two());
            holds(&text, &[(&format!("{n}.body"), v), (&format!("{o}.body"), PLATE)])
        };
        of("", &format!("{n}.pin cut {n}.body\n"), PLATE - PIN);
        of("", &format!("{n}.pin common {n}.body\n"), PIN);
        of("", &format!("{n}.pin cut {n}.a\n"), PLATE - PIN);
        of(hole, &format!("{n}.hole cut {n}.body\n"), PLATE - PIN);
        of("", &format!("{n}.on.far round(r: 1mm) {n}.on.side\n"), PLATE - round);
        of("", &format!("{n}.on.far chamfer(d: 1mm) {n}.on.side\n"), PLATE - 10.0);
        of("", &format!("{o}.boss union {n}.body\n"), PLATE + BOSS);
        of("", &format!("component Post() \
            gives (post: solid) {{\nin std.front {{\n{}}}\nconstruction post := solid(\
            std.solids.Prism(face(z), from: 5mm, to: 9mm))\n}}\nin f{k} {{ by := Post() }}\n\
            by.post union {n}.body\n", square("z", 10.0)), PLATE + BOSS);
        // a set over a body is a solid of its own, and the body it reads is as it was
        let sk = of("", &format!("made := solid({{ q | q in {n}.body; q not in {n}.pin }})\n"), PLATE);
        assert_eq!(placed_from(&sk, &["two.body"]), ["one.body"]);
    }
}

/// Of three, those left alone and those changed alike are each one evaluation, whichever comes first.
#[test]
fn of_three_instances_only_the_one_named_is_its_own() {
    const ALL: [&str; 3] = ["one.body", "two.body", "three.body"];
    let of = |named: &[&str], from: [&str; 3]| {
        let said: String = named.iter().map(|n| format!("{n}.boss union {n}.body\n")).collect();
        let want = ALL.map(|b| (b, PLATE + if named.iter().any(|n| b == format!("{n}.body")) { BOSS } else { 0.0 }));
        let sk = holds(&format!("{}{}{said}", part(""), three()), &want);
        assert_eq!(placed_from(&sk, &ALL), from, "{named:?}");
        let (one, builds) = counted(|| ALL.map(|n| {
            let i = (0..sk.solids.len()).find(|&i| sk.solid_name(i) == n).unwrap();
            sk.evaluated_solid(i, Report).unwrap().volume()
        }));
        assert!(one[0] > 0.0);
        let evaluated = builds.iter().filter(|(k, _)| *k == gcs_core::progress::Kind::Evaluate).count();
        let mut own = from.to_vec();
        own.sort();
        own.dedup();
        assert_eq!(evaluated, own.len(), "{named:?}: {builds:?}");
    };
    of(&[], ["one.body"; 3]);
    of(&["one"], ["one.body", "two.body", "two.body"]);
    of(&["two"], ["one.body", "two.body", "one.body"]);
    of(&["three"], ["one.body", "one.body", "three.body"]);
    of(&["one", "two"], ["one.body", "one.body", "three.body"]);
    of(&["two", "three"], ["one.body", "two.body", "two.body"]);
}

/// An instance an instance holds: changed from outside both, and by the component that holds it.
#[test]
fn an_instance_an_instance_holds_is_changed_alone() {
    let held = "component Outer() \
        gives (inner: group) {\n in std.front { inner := Part() }\n shell := solid(inner.body)\n}\n";
    let outers = stood(&[("one", "Outer()"), ("two", "Outer()")]);
    for (n, o) in [("one", "two"), ("two", "one")] {
        holds(&format!("{}{held}{outers}{n}.inner.boss union {n}.inner.body\n", part("")),
              &[(&format!("{n}.shell"), PLATE + BOSS), (&format!("{o}.shell"), PLATE)]);
    }
    let holding = "component Outer() \
        gives (inner: group) {\n in std.front {\n inner := Part()\n }\n in std.top {\n other := Part()\n }\n\
        inner.boss union inner.body\n}\n";
    let sk = holds(&format!("{}{holding}{outers}", part("")), &[("one.inner.body", PLATE + BOSS),
        ("one.other.body", PLATE), ("two.inner.body", PLATE + BOSS), ("two.other.body", PLATE)]);
    assert_eq!(placed_from(&sk, &["two.inner.body", "one.other.body", "two.other.body"]),
               ["one.inner.body", "one.other.body", "one.other.body"]);
    holds(&format!("{}{holding}{}", part(""), stood(&[("one", "Outer()"), ("two", "Part()")])),
          &[("one.inner.body", PLATE + BOSS), ("one.other.body", PLATE), ("two.body", PLATE)]);
}

/// One copy of a `ring`'s instance, the first or another: every other is one evaluation turned.
#[test]
fn a_copy_of_a_ring_is_changed_alone() {
    let ring = "in std.front {\n o := point hint((50, 0))\n fix((50, 0)) o\n ring 4 about o { p := Part() }\n}\n";
    for k in [0, 2] {
        let names: Vec<String> = (0..4).map(|j| format!("p[{j}].body")).collect();
        let want: Vec<(&str, f64)> = names.iter().enumerate()
            .map(|(j, n)| (n.as_str(), if j == k { PLATE + BOSS } else { PLATE })).collect();
        let sk = holds(&format!("{}{ring}p[{k}].boss union p[{k}].body\n", part("")), &want);
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        let first = if k == 0 { names[1] } else { names[0] };
        let from: Vec<&str> = (0..4).map(|j| if j == k { names[k] } else { first }).collect();
        assert_eq!(placed_from(&sk, &names), from);
    }
}

/// A mirrored instance and its unmirrored fellow, either changed: an image is its own body's.
#[test]
fn a_mirrored_instance_is_changed_alone() {
    for mirrored in ["one", "two"] {
        let call = |n: &str| if n == mirrored { "Part() mirrored(side)" } else { "Part()" };
        let both = stood(&[("one", call("one")), ("two", call("two"))]);
        let of = |said: &str, a: f64, b: f64| holds(&format!("{}{both}{said}", part("")), &[("one.body", a), ("two.body", b)]);
        of("one.boss union one.body\n", PLATE + BOSS, PLATE);
        of("two.boss union two.body\n", PLATE, PLATE + BOSS);
        let sk = of("", PLATE, PLATE);
        assert_eq!(placed_from(&sk, &["two.body"]), ["one.body"]);
    }
}

/// What the instance makes of the changed body is changed with it, by its operand and by the faces
/// it reads, and the other instance's is not: read whoever asks, `--step` among them, which the
/// body itself was right in.
#[test]
fn what_an_instance_makes_of_a_changed_body_is_its_own() {
    let round = (1.0 - std::f64::consts::PI / 4.0) * 20.0;
    for (n, o) in [("one", "two"), ("two", "one")] {
        let (lid, other) = (format!("{n}.lid"), format!("{o}.lid"));
        holds(&format!("{}{}{n}.boss union {n}.body\n", part("lid := solid(body)\n"), two()),
              &[(&lid, PLATE + BOSS), (&other, PLATE)]);
        // rounded in the component, and cut outside it
        let broken = "body.a.far round(r: 1mm) body.a.pa\nbody.a.near chamfer(d: 1mm) body.a.pc\n";
        holds(&format!("{}{}{n}.pin cut {n}.body\n", part(broken), two()),
              &[(&format!("{n}.body"), PLATE - PIN - round - 10.0), (&format!("{o}.body"), PLATE - round - 10.0)]);
    }
}

/// **A body the drawing is driven by draws its whole instance**: a disc's radius is what makes the
/// body 1000 mm³, so a boss of 64 joined to it from outside makes the disc smaller, and with it a
/// plate of the same outline that nothing was joined to.  The other instance's keeps its own.
#[test]
fn a_solid_drawn_by_a_measure_of_a_changed_body_is_its_own() {
    let sized = format!("{USE}component Part() \
        gives (boss: solid, body: solid) {{\nin std.front {{\n o := point hint((0, 0))\n fix((0, 0)) o\n\
        rim := circle(center: o) hint(r: 7mm)\n{}}}\nbody := solid(std.solids.Prism(face(rim), from: 0mm, to: 5mm))\n\
        construction boss := solid(std.solids.Prism(face(t), from: 5mm, to: 9mm))\n\
        plate := solid(std.solids.Prism(face(rim), from: 20mm, to: 21mm))\nvolume(1000mm^3) body\n}}\n\
        in std.front {{\n one := Part()\n two := Part()\n}}\n", square("t", 2.0));
    let plate = |sk: &Sketch, n: &str| {
        let i = (0..sk.solids.len()).find(|&i| sk.solid_name(i) == n).unwrap();
        afresh(sk).evaluated_solid(i, Report).unwrap().volume()
    };
    for (n, o) in [("one", "two"), ("two", "one")] {
        let (_, sk) = read_solved(&format!("{sized}{n}.boss union {n}.body\n"));
        for (of, want) in [(n, 936.0 / 5.0), (o, 200.0)] {
            let got = plate(&sk, &format!("{of}.plate"));
            assert!((got - want).abs() < 0.1, "`{of}.plate` is {got}, and {want}: `{n}` was changed");
        }
    }
    let (_, sk) = read_solved(&sized);
    assert_eq!(placed_from(&sk, &["two.body", "two.plate"]), ["one.body", "one.plate"]);
    // measured from outside, an instance is drawn as it was
    let (_, sk) = read_solved(&format!("{sized}claim volume(>= 999mm^3) one.body\n"));
    assert_eq!(placed_from(&sk, &["two.body", "two.plate"]), ["one.body", "one.plate"]);
}
