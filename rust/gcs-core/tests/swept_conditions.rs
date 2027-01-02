//! **Conditions on the faces of a body a sweep has cut** (#1974): a gear's blank with its tooth spaces
//! cut by a rack rolling on it, whose faces a set's condition and a claim read as any other body's.
//! Through 0.413 each was refused (E103), had no answer, or — `meets` in a set — held of every face
//! unread; and the faces two members share came to none of them (W116).
use gcs_core::program::{judge_faces, solid_diagnostics, Code, Elaborated, FacesJudged};
use gcs_core::progress::{self, Listener, Made, Work};
use gcs_core::report::{face_claim_text, face_claims_json};
use std::cell::Cell;
use std::f64::consts::PI;
use std::rc::Rc;

use crate::common::linked::{build, solving};
use crate::common::solid_named;

/// The gear's blank is `tube` and `bar` kept in common: two rings from 3 to 9.8 off one axis, from 0
/// to 5 and from −2 to 3 along it, so its bore and its rim are both members' and it stands 3 high.  `cuts`
/// says what cuts it, and what is written before and after; `slide` is how far the rack goes in a turn.
fn gear(slide: &str, cuts: &str) -> String {
    let (mut sections, mut solids) = (String::new(), String::new());
    for (n, r0, z0, z1) in [("tube", 3.0, 0.0, 5.0), ("bar", 3.0, -2.0, 3.0), ("rod", 0.0, 0.0, 5.0)] {
        for (k, (r, z)) in [(r0, z0), (9.8, z0), (9.8, z1), (r0, z1)].iter().enumerate() {
            sections += &format!("  {n}{k} := point\n  fix(({r}, {z})) {n}{k}\n");
        }
        for (k, side) in ["lo", "out", "hi", "in"].iter().enumerate() {
            sections += &format!("  {n}_{side} := line({n}{k}, {n}{})\n", (k + 1) % 4);
        }
        solids += &format!("construction {n} := solid(std.solids.Revolution(face({n}_lo, {n}_out, {n}_hi, {n}_in), about: axle))\n");
    }
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.rounds (round, chamfer)\n\
        use std.place (right_of, above)\nuse std.motion (spins, slides)\nin std.top {{\n  o := point\n  o coincident std.top.origin\n  \
        s0 := point\n  s1 := point\n  s0 right_of(d: 9mm) o\n  s1 above(d: 10mm) s0\n  construction pitch := line(s0, s1)\n  \
        t0 := point\n  t1 := point\n  t2 := point\n  t3 := point\n  fix((8, -0.42)) t0\n  fix((8, 0.42)) t1\n  \
        fix((11, 1.51)) t2\n  fix((11, -1.51)) t3\n  tip := line(t0, t1)\n  right := line(t1, t2)\n  back := line(t2, t3)\n  \
        left := line(t3, t0)\n}}\nin std.front {{\n  ax0 := point\n  ax1 := point\n  fix((0, 0)) ax0\n  fix((0, 1)) ax1\n  \
        construction axle := line(ax0, ax1)\n{sections}}}\n{solids}\
        construction tooth := solid(std.solids.Prism(face(tip, right, back, left), from: -20mm, to: 20mm))\n\
        turn := frame\nturn spins(1) o\nfeed := frame\nfeed slides({slide}) pitch\n\
        construction space := solid({{ p | some t: p in tooth at(under: feed, seen_from: turn) t }})\n\
        body := solid({{ q | q in tube; q in bar }})\n{cuts}\n")
}

/// The rack rolling on the pitch circle.
const ROLLS: &str = "2 * pi * 9mm";
const ONE: &str = "space cut body\n";
const THREE: &str = "repeat 3 as i {\n  construction indexed := space at(under: turn) i * 120deg\n  indexed cut body\n}\n";

/// The gear with `cuts`, solved, nothing said of it.
fn drawn(cuts: &str) -> Elaborated {
    let e = solving(build(&gear(ROLLS, cuts)));
    let said = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(e.diags.is_empty() && said.is_empty(), "{cuts}: {:?} {said:?}", e.diags);
    e
}

fn judged(e: &Elaborated) -> Vec<(FacesJudged, String)> {
    e.face_claims.iter().map(|c| judge_faces(&e.sketch, &e.map, c)).map(|j| {
        let said = face_claim_text(e.sketch.units, &j);
        (j, said)
    }).collect()
}

fn volume(e: &Elaborated) -> f64 {
    let say = gcs_core::brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
    let b = gcs_core::brep::export::exported(&e.sketch, solid_named(e, "body"), None, None, &say);
    gcs_core::brep::props::volume(&b.unwrap_or_else(|r| panic!("{}", r.message)).solid)
}

/// What a chamfer of `D` takes round one end of the bore.
fn bevel() -> f64 { 2.0 * PI * (3.0 + D / 3.0) * D * D / 2.0 }
const D: f64 = 0.3;

/// How many times `body` was built.
#[derive(Default)]
struct Builds(Cell<usize>);

impl Listener for Builds {
    fn begin(&self, _: &Work) {}
    fn end(&self, _: &Work, _: f64, _: f64) {}
    fn made(&self, what: Made, subject: &str) {
        if what == Made::Built && subject == "body" { self.0.set(self.0.get() + 1); }
    }
}

/// What `work` comes to, and how many times it built `body`.
fn counted<T>(work: impl FnOnce() -> T) -> (T, usize) {
    let heard = Rc::new(Builds::default());
    let made = progress::listen(heard.clone(), work);
    (made, heard.0.get())
}

/// **Each condition, in a set**, written after the cuts and before them, one tooth space cut and three:
/// the faces it holds, counted by a claim that holds of each.  A space leaves three faces, and parts the
/// rim where there are more.
#[test]
fn a_set_reads_each_condition() {
    for (cut, n) in [(ONE, 1), (THREE, 3)] {
        let sets = [
            // the two ends; the bore; a tooth space's floor, 2.24 each
            ("big", "a in body.faces; area(a) > 200mm^2", "area(b) > 200mm^2", 2),
            ("bore", "a in body.faces; radius(a) == 3mm", "b == body.tube.tube_in", 1),
            ("floors", "a in body.faces; area(a) < 3mm^2", "area(b) > 2mm^2", n),
            ("beside", "a in body.faces; a meets body.tube.tube_in", "area(b) > 200mm^2", 2),
            ("flat", "a in body.tube.faces; a perpendicular std.z", "b == body.tube.tube_lo", 1),
            ("under", "a in body.faces; tube0 in a; not (area(a) > 200mm^2)", "b == body.tube.tube_in", 1),
            ("widest", "a in body.faces; every b in body.faces: area(b) <= area(a)", "area(b) > 200mm^2", 2),
            // the faces both members have: the bore and the rim
            ("both", "a in body.tube.faces; a in body.bar.faces", "b meets body.tube.tube_lo", 2),
            ("one", "a in body.tube.faces; a not in body.bar.faces", "b == body.tube.tube_lo", 1),
            ("named", "a in body.bar.faces; a != body.tube.tube_in; a != body.tube.tube_out", "b == body.bar.bar_hi", 1),
        ];
        let text: String = sets.iter().map(|(name, set, held, _)|
            format!("{name} := {{ a | {set} }}\nclaim every b in {name}.faces: {held}\n")).collect();
        for (k, doc) in [format!("{cut}{text}"), format!("{text}{cut}")].iter().enumerate() {
            let e = drawn(doc);
            for ((j, said), (name, .., of)) in judged(&e).iter().zip(&sets) {
                assert!(j.holds == Ok(true) && j.of == *of, "{name}, {n} cut, order {k}: {said}");
            }
        }
    }
}

/// **A round and a chamfer take such a set**: the bore's ends, both and one, each the closed form.
#[test]
fn a_chamfer_takes_a_set_chosen_by_a_condition() {
    let whole = volume(&drawn(ONE));
    for (set, ends) in [("a in body.faces; area(a) > 200mm^2", 2.0), ("a in body.tube.faces; a meets body.tube.tube_in", 1.0)] {
        let e = drawn(&format!("{ONE}ends := {{ a | {set} }}\nbody.bar.bar_in chamfer(d: {D}mm) ends"));
        let took = whole - volume(&e);
        assert!((took - ends * bevel()).abs() < 1e-6, "{set}: took {took}, not {}", ends * bevel());
    }
}

/// **A claim waits until the solids are built**, and is judged of the body as it is cut, never of its
/// blank: the rim is less than the blank's `2π·9.8·3 = 184.7`.  What it reads is said with how far
/// a fitted face may stand off, and is refuted by the face that breaks it.
#[test]
fn a_claim_is_judged_of_the_body_as_it_is_cut() {
    let claims = [
        ("every a in body.faces: area(a) > 2mm^2", Ok(true), 7),
        ("every a in body.tube.faces: area(a) != 184mm^2 and area(a) < 300mm^2", Ok(true), 3),
        ("every a in body.tube.tube_out.faces: area(a) < 180mm^2", Ok(true), 1),
        ("every a in body.faces: area(a) > 3mm^2", Ok(false), 7),
        ("every a in body.tube.faces: a meets body.tube.tube_lo or a == body.tube.tube_lo", Ok(true), 3),
        ("every a in body.tube.faces: a == body.tube.tube_lo or a in body.bar.faces", Ok(true), 3),
        ("every a in body.tube.faces: a perpendicular std.z or a parallel std.z", Ok(true), 3),
    ];
    let text: String = claims.iter().map(|(c, ..)| format!("claim {c}\n")).collect();
    for doc in [format!("{ONE}{text}"), format!("{text}{ONE}")] {
        let e = drawn(&doc);
        let all = judged(&e);
        for ((j, said), (c, holds, of)) in all.iter().zip(&claims) {
            assert!(j.holds == *holds && j.of == *of, "{c}: {said}");
            assert!(said.contains(" faces, read to 0.01 mm") || said.ends_with("one face, read to 0.01 mm"), "{said}");
        }
        assert!(all[3].1.ends_with("refuted by `body.space.tip`, of 7 faces, read to 0.01 mm: area(a) = 2.24 mm^2"), "{}", all[3].1);
        let json = face_claims_json(e.sketch.units, &[all[0].0.clone()]).dump(None);
        assert!(json.contains("\"read_to\":0.01"), "{json}");
    }
}

/// **A body is built once for what is asked of it, and not at all for what is not** (#1974): naming its
/// faces, rounding them and choosing them by names of their own builds nothing as the document is read;
/// a condition builds it once, for every set, every claim and the file.
#[test]
fn a_body_is_built_once_and_only_where_it_is_asked_of() {
    let read = |more: &str| {
        let (e, n) = counted(|| solving(build(&gear(ROLLS, &format!("{ONE}{more}")))));
        assert!(e.diags.is_empty(), "{more}: {:?}", e.diags);
        (e, n)
    };
    for none in ["", "body.tube.tube_in chamfer(d: 0.3mm) body.tube.tube_lo",
                 "rest := { a | a in body.tube.faces; a != body.tube.tube_in }\nbody.tube.tube_in chamfer(d: 0.3mm) rest"] {
        assert_eq!(read(none).1, 0, "{none}");
    }
    let (e, n) = read("claim every a in body.faces: area(a) > 1mm^2\nclaim every a in body.faces: area(a) < 300mm^2");
    assert_eq!(n, 0, "a claim waits");
    assert_eq!(counted(|| (judged(&e), volume(&e))).1, 1, "two claims and the file");
    let (e, n) = read("big := { a | a in body.faces; area(a) > 200mm^2 }\nnear := { a | a in big.faces; a meets body.tube.tube_in }\n\
        claim every a in near.faces: area(a) > 1mm^2");
    assert_eq!(n, 1, "two sets");
    assert_eq!(counted(|| (judged(&e), volume(&e))).1, 0, "and the claim and the file read that build");
}

/// **What no stage can read is refused once**, at the condition, which it names, with why: a body the
/// kernel does not build — the rack sliding too little a turn to clear it — and a set of a body made
/// with it.  A claim of such a body has no answer.
#[test]
fn a_condition_no_stage_can_read_is_refused_once() {
    let said = |slide: &str, more: &str| -> Vec<(Code, String)> {
        build(&gear(slide, &format!("{ONE}{more}"))).diags.into_iter().map(|d| (d.code, d.message)).collect()
    };
    for cond in ["area(a) > 200mm^2", "a meets body.tube.tube_in", "tube0 in a", "a perpendicular std.z"] {
        let d = said("2mm", &format!("big := {{ a | a in body.faces; {cond} }}\nbody.tube.tube_in chamfer(d: 0.3mm) big"));
        let [(Code::E103, m)] = &d[..] else { panic!("{cond}: {d:?}") };
        assert!(m.starts_with(&format!("`{cond}`: ")) && m.contains("is not clear of it"), "{m}");
    }
    let d = said(ROLLS, "ringed := solid({ q | q in bar; q not in near })\nspace cut ringed\n\
        big := { a | a in ringed.faces; area(a) > 50mm^2 }\nnear := solid({ p | p in rod; p distance(<= 0.5mm) big })");
    let [(Code::E003, m)] = &d[..] else { panic!("{d:?}") };
    assert!(m.contains("`ringed` is made with it"), "{m}");
}

/// **A region's set takes them too**: what is within half a millimetre of the faces an area chooses,
/// by a distance from the set and by `some` point of it, is what is within that of the same faces named.
#[test]
fn a_region_takes_a_set_chosen_by_a_condition() {
    let near = |set: &str, says: &str| {
        let e = drawn(&format!("{ONE}ends := {{ a | a in body.faces; {set} }}\nconstruction near := solid({{ p | p in rod; {says} }})"));
        format!("{:?}", e.sketch.solids[solid_named(&e, "near")].def)
    };
    for says in ["p distance(<= 0.5mm) ends", "some q in ends: p distance(<= 0.5mm) q"] {
        let named = near("a == body.tube.tube_lo or a == body.bar.bar_hi", says);
        assert!(named.contains("tube_lo") && named.contains("bar_hi") && !named.contains("tube_in"), "{named}");
        assert_eq!(near("area(a) > 200mm^2", says), named, "{says}");
    }
}
