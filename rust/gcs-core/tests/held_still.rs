//! **A solid built once per state of the drawing, whoever asks** (#994): a body rounded all over
//! is a region for each edge and corner, each lowered and gated against its field — the dear part
//! of the round — and every asker (the elaboration's passes, the reading where the drawing solves,
//! the refusals, the report's evaluation) reads the one made, so a run makes each once; an edit
//! makes again only what reads what it moved.  Held by counting what the core says it made
//! (`progress::Made`), never by the clock.
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use gcs_core::model::Sketch;
use gcs_core::progress::{self, Listener, Made, Work};
use gcs_core::solid::ApproximationPolicy;
use gcs_core::solve::{solve, SolveOpts};

use crate::common::lenient::{read, solved};
use crate::common::rounds;

/// What was made of each solid, by what and the solid's name, and how many times.
#[derive(Default)]
struct Tally(RefCell<BTreeMap<(Made, String), usize>>);

impl Listener for Tally {
    fn begin(&self, _: &Work) {}
    fn end(&self, _: &Work, _: f64, _: f64) {}
    fn made(&self, what: Made, subject: &str) {
        *self.0.borrow_mut().entry((what, subject.to_string())).or_default() += 1;
    }
}

impl Tally {
    /// Each solid whose name `which` takes, and how many times `what` was made of it.
    fn of(&self, what: Made, which: impl Fn(&str) -> bool) -> BTreeMap<String, usize> {
        self.0.borrow().iter().filter(|((m, s), _)| *m == what && which(s))
            .map(|((_, s), n)| (s.clone(), *n)).collect()
    }
}

/// A plate as `whole` with `pockets` square pockets cut in its top (`rounds::pocketed`), each
/// pocket's own edges rounded, then the whole rounded over as `all`.
fn pocketed(pockets: usize) -> String {
    let mut round = String::new();
    for k in 0..pockets {
        round += &format!("p{k} := round(r: 0.5mm) whole.pk{k}\n");
    }
    rounds::pocketed(pockets, &(round + "all := solid(whole)\nr := round(r: 0.5mm) all\n"))
}

/// `sk`'s solid called `name`, evaluated as a report reads it: its volume.
fn volume(sk: &Sketch, name: &str) -> f64 {
    let i = sk.solid_called(name).unwrap();
    sk.evaluated_solid(i, ApproximationPolicy::Report).unwrap().volume()
}

/// A run of `src` as `solventc --where all.volume` makes it: elaborated, solved on a copy, its
/// refusals read, the report's solid evaluated — what each made, and the volume.
fn run(src: &str) -> (Tally, f64) {
    let tally = Rc::new(Tally::default());
    let v = progress::listen(tally.clone(), || {
        let (e, d) = read(src);
        assert!(e.ok(), "{d:?}");
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).settled());
        let said = gcs_core::program::solid_diagnostics(&sk, &e.map, &e.program);
        assert!(said.is_empty(), "{said:?}");
        volume(&sk, "all")
    });
    (Rc::try_unwrap(tally).ok().unwrap(), v)
}

#[test]
fn every_region_of_a_body_rounded_all_over_is_lowered_once_a_run() {
    let (tally, v) = run(&pocketed(2));
    // the plate less two pockets, each pocket's edges and then every edge rounded: material less
    // than the sharp body's, and more than nothing
    let sharp = (24.0 * 14.0 * 10.0) - 2.0 * (6.0 * 6.0 * 4.0);
    assert!(v > 0.9 * sharp && v < sharp, "{v} against {sharp}");
    let lowered = tally.of(Made::Lowered, |_| true);
    // the pockets' rounds and the round over the whole both lower their regions …
    assert!(lowered.keys().any(|s| s.starts_with("p0")), "{lowered:?}");
    assert!(lowered.keys().any(|s| s.starts_with("r")), "{lowered:?}");
    // … each once: the elaboration's three passes, the reading where it solves, the refusals and
    // the report all read the one lowering (they made the pockets' four times, #994)
    let again: Vec<_> = lowered.iter().filter(|(_, &n)| n > 1).collect();
    assert!(again.is_empty(), "lowered again: {again:?}");
    // and each body is built once for each state of the drawing it is in: as the stratum its own
    // rounds read — `whole` with its pockets sharp, `all` as `whole`'s rounds leave it, the faces of
    // `all` named only once those are made (`stands_on`) — and once with them, never again for an
    // asker that reads the same (#994)
    let built = tally.of(Made::Built, |s| s == "whole" || s == "all");
    assert_eq!(built.get("whole"), Some(&2), "{built:?}");
    assert_eq!(built.get("all"), Some(&2), "{built:?}");
}

/// Two plates, `one` and `two`, each with a pocket, each rounded all over.
fn two_plates() -> String {
    let mut s = String::from("unit mm\nuse std\nuse std.solids (cut, union)\n\
                              use std.rounds (round)\nin std.top {\n");
    for (k, x) in [(1, 0), (2, 40)] {
        s += &format!("a{k} := point\nb{k} := point\nc{k} := point\nd{k} := point\n\
            fix(({x}, 0)) a{k}\nfix(({}, 0)) b{k}\nfix(({}, 14)) c{k}\nfix(({x}, 14)) d{k}\n\
            e{k} := point\nf{k} := point\ng{k} := point\nh{k} := point\n\
            fix(({}, 4)) e{k}\nfix(({}, 4)) f{k}\nfix(({}, 10)) g{k}\nfix(({}, 10)) h{k}\n",
            x + 14, x + 14, x + 4, x + 10, x + 10, x + 4);
    }
    s += "}\n";
    for (k, name) in [(1, "one"), (2, "two")] {
        s += &format!("slab{k} := solid(std.solids.Prism(face(a{k}, b{k}, c{k}, d{k}, -> close), \
                       from: 0mm, to: 10mm))\n{name} := solid(slab{k})\n\
                       hole{k} := solid(std.solids.Prism(face(e{k}, f{k}, g{k}, h{k}, -> close), \
                       from: 6mm, to: 11mm))\nhole{k} cut {name}\n");
    }
    s + "r1 := round(r: 0.5mm) one\nr2 := round(r: 0.5mm) two\n"
}

#[test]
fn an_edit_lowers_again_only_the_regions_that_read_what_it_moved() {
    let (e, d) = read(&two_plates());
    assert!(e.ok(), "{d:?}");
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).settled());
    let before = [volume(&sk, "one"), volume(&sk, "two")];
    // the second plate's pocket made a millimetre wider: a corner of it moved
    let g2 = e.map.ent_named("g2").unwrap();
    let x = sk.own_params(g2)[0] as usize;
    sk.params[x].value += 1.0;
    let tally = Rc::new(Tally::default());
    let after = progress::listen(tally.clone(), || [volume(&sk, "one"), volume(&sk, "two")]);
    // the first plate is the solid it was, read from what was made; the second is made again
    assert_eq!(after[0], before[0]);
    assert!(after[1] < before[1], "{after:?} against {before:?}");
    let lowered = tally.of(Made::Lowered, |_| true);
    assert!(lowered.keys().any(|s| s.starts_with("r2")), "{lowered:?}");
    assert!(lowered.keys().all(|s| s.starts_with("r2")), "the first plate's again: {lowered:?}");
    let built = tally.of(Made::Built, |_| true);
    assert!(!built.contains_key("one") && built.contains_key("two"), "{built:?}");
}

/// What was built, kept by kind and identity, as a folder beside the document keeps it, and the
/// kinds saved, one a save.
#[derive(Debug, Default)]
struct Shelf(RefCell<BTreeMap<(String, u64), Vec<u8>>>, RefCell<Vec<String>>);

impl gcs_core::solid::Store for Shelf {
    fn exact_parts(&self) -> bool {
        true
    }
    fn load(&self, kind: &str, id: u64) -> Option<Vec<u8>> {
        self.0.borrow().get(&(kind.to_string(), id)).cloned()
    }
    fn save(&self, kind: &str, id: u64, bytes: Vec<u8>) {
        self.1.borrow_mut().push(kind.to_string());
        self.0.borrow_mut().insert((kind.to_string(), id), bytes);
    }
}

/// **Another run reads back every body the first built** (`Incremental::body`): the same solid, to
/// the bit, no region of it lowered again; and an edit to one plate of two builds that plate and
/// reads the other.
#[test]
fn another_run_reads_back_the_bodies_an_edit_leaves_alone() {
    let shelf = Rc::new(Shelf::default());
    let run = |src: &str| {
        let (p, errors) = gcs_core::syntax::parse(src);
        assert!(errors.is_empty(), "{errors:?}");
        let mut p = p;
        let linked = gcs_core::modules::link(&mut p, &mut |n: &str| gcs_core::library::resolve(n));
        assert!(linked.is_empty(), "{linked:?}");
        let mut kept = gcs_core::solid::Incremental::default();
        kept.store = Some(shelf.clone());
        let tally = Rc::new(Tally::default());
        let volumes = progress::listen(tally.clone(), || {
            let mut e = gcs_core::program::elaborate_with(&p, Some(Rc::new(kept)));
            assert!(e.ok(), "{:?}", e.diags);
            assert!(solve(&mut e.sketch, SolveOpts::default()).settled());
            ["one", "two"].map(|name| {
                let s = e.sketch.exact_solid(e.sketch.solid_called(name).unwrap()).unwrap();
                gcs_core::brep::props::volume(&s.brep)
            })
        });
        (Rc::try_unwrap(tally).ok().unwrap(), volumes)
    };
    let src = two_plates();
    let (first, made) = run(&src);
    let of = |t: &Tally, what: Made, name: &str| t.of(what, |s| s == name).values().sum::<usize>();
    for name in ["one", "two"] {
        assert!(of(&first, Made::Built, name) > 0);
    }
    let (second, back) = run(&src);
    assert_eq!(back.map(f64::to_bits), made.map(f64::to_bits));
    assert!(second.of(Made::Lowered, |_| true).is_empty(), "{:?}", second.0);
    for name in ["one", "two"] {
        assert!(of(&second, Made::BodyReused, name) > 0, "{name}: {:?}", second.0);
    }
    // the second plate cut deeper: its slab's top a millimetre lower
    let edited = src.replacen("slab2 := solid(std.solids.Prism(face(a2, b2, c2, d2, -> close), \
                               from: 0mm, to: 10mm))",
                              "slab2 := solid(std.solids.Prism(face(a2, b2, c2, d2, -> close), \
                               from: 0mm, to: 9mm))", 1);
    assert_ne!(edited, src);
    let (third, after) = run(&edited);
    assert_eq!(after[0].to_bits(), made[0].to_bits());
    assert!(after[1] < made[1]);
    let lowered = third.of(Made::Lowered, |_| true);
    assert!(!lowered.is_empty() && lowered.keys().all(|s| s.starts_with("r2")), "{lowered:?}");
}

/// **Another run steps no family the first stepped** (`Incremental::kept`): the march along a face
/// family's parameter and the walls read of it are kept beside the bodies, by the digest of all the
/// stepping reads, and read back they are the same: the rounds rolled on them are the first run's to
/// the bit, though every body made of them is thrown away.  The stem moved, and it is stepped again.
#[test]
fn another_run_reads_back_the_march_of_a_family() {
    let shelf = Rc::new(Shelf::default());
    let run = |src: &str| {
        let (mut p, errors) = gcs_core::syntax::parse(src);
        assert!(errors.is_empty(), "{errors:?}");
        let linked = gcs_core::modules::link(&mut p, &mut |n: &str| gcs_core::library::resolve(n));
        assert!(linked.is_empty(), "{linked:?}");
        let mut kept = gcs_core::solid::Incremental::default();
        kept.store = Some(shelf.clone());
        let mut e = gcs_core::program::elaborate_with(&p, Some(Rc::new(kept)));
        assert!(e.ok(), "{:?}", e.diags);
        assert!(solve(&mut e.sketch, SolveOpts::default()).settled());
        let s = e.sketch.exact_solid(e.sketch.solid_called("part").unwrap()).unwrap();
        gcs_core::brep::props::volume(&s.brep)
    };
    // how many marches and walls are saved by a run
    let saved = |src: &str| {
        shelf.1.borrow_mut().clear();
        let volume = run(src);
        let of = |kind: &str| shelf.1.borrow().iter().filter(|k| *k == kind).count();
        (volume, of("march"), of("walls"))
    };
    let (first, march, walls) = saved(crate::family_rounds::BOAT);
    assert!(march > 0 && walls > 0, "{:?}", shelf.1.borrow());
    shelf.0.borrow_mut().retain(|(kind, _), _| kind == "march" || kind == "walls");
    let (again, march, walls) = saved(crate::family_rounds::BOAT);
    assert_eq!((again.to_bits(), march, walls), (first.to_bits(), 0, 0), "read back, none made");
    let longer = crate::family_rounds::BOAT.replacen("b: 30mm", "b: 31mm", 1);
    assert_ne!(longer, crate::family_rounds::BOAT);
    let (more, march, walls) = saved(&longer);
    assert!(more > first && march > 0 && walls > 0, "stepped again: {more}, {march}, {walls}");
}

/// **What a pass of the elaboration built, the next finds, whatever takes its index**
/// (`Memo::carried`): a pass that draws more solids before one moves its index on, and another
/// solid takes the index it was built under; that one built, the first is still found, once.
#[test]
fn a_body_an_earlier_pass_built_is_found_after_another_takes_its_index() {
    let slab = |name: &str, x: i32| format!(
        "in std.top {{\n  a{name} := point\n  b{name} := point\n  c{name} := point\n  fix(({x}, 0)) a{name}\n  \
         fix(({}, 0)) b{name}\n  fix(({x}, 9)) c{name}\n}}\ns{name} := solid(std.solids.Prism(\
         face(a{name}, b{name}, c{name}, -> close), from: 0mm, to: 10mm))\n{name} := solid(s{name})\n", x + 14);
    let doc = |of: &[(&str, i32)]| {
        let text = of.iter().map(|&(n, x)| slab(n, x)).collect::<String>();
        let (e, d) = read(&format!("unit mm\nuse std\nuse std.solids\n{text}"));
        assert!(e.ok(), "{d:?}");
        e.sketch
    };
    let tally = Rc::new(Tally::default());
    progress::listen(tally.clone(), || {
        let mut before = doc(&[("first", 0)]);
        let mut after = doc(&[("other", 30), ("first", 0)]);
        let at = |sk: &Sketch, name: &str| sk.solid_called(name).unwrap();
        assert_eq!(at(&before, "first"), at(&after, "other"), "the one takes the other's index");
        let built = before.exact_solid(at(&before, "first")).unwrap();
        after.caches = std::mem::take(&mut before.caches).carried();
        after.exact_solid(at(&after, "other")).unwrap();
        assert!(Rc::ptr_eq(&built, &after.exact_solid(at(&after, "first")).unwrap()));
        // and once the elaboration ends, for whoever builds on it
        after.caches = std::mem::take(&mut after.caches).settled(&after.solids);
        assert!(Rc::ptr_eq(&built, &after.exact_solid(at(&after, "first")).unwrap()));
    });
    let built = tally.of(Made::Built, |_| true);
    assert_eq!(built, BTreeMap::from([("first".to_string(), 1), ("other".to_string(), 1)]));
}

/// **A family is stepped once though its station states which way a triangle turns**
/// (`Stepping::stands`): that is said to the drawing only as an elaboration's last pass ends, after
/// the passes that name its walls built the bodies it is of, and every station solved without it
/// keeps it: `kept`, which no round is of, is built once.
#[test]
fn a_family_is_not_stepped_again_for_a_turn_its_stations_keep() {
    let boat = crate::family_rounds::BOAT
        .replacen("  transom := line(b.k0, a.k0)\n  f := face(a, b, transom)\n",
                  "  tip := point\n  tip distance(9mm) a.k0\n  tip distance(9mm) b.k0\n  \
                   ccw(a.k0, b.k0, tip)\n  down := line(b.k0, tip)\n  up := line(tip, a.k0)\n  \
                   f := face(a, b, down, up)\n", 1)
        .replacen("part := solid(hull)", "kept := solid(hull)\npart := solid(kept)", 1)
        .replace("part.hull", "part.kept.hull")
        .replacen("use std\n", "use std\nuse std.solids\n", 1);
    let tally = Rc::new(Tally::default());
    progress::listen(tally.clone(), || {
        let (e, d) = read(&boat);
        assert!(e.ok(), "{d:?}");
        assert!(!e.sketch.orientations.is_empty(), "the station's turn is stated");
        assert!(e.sketch.exact_solid(e.sketch.solid_called("part").unwrap()).is_ok());
    });
    assert_eq!(tally.of(Made::Built, |s| s == "kept"), BTreeMap::from([("kept".to_string(), 1)]));
}

/// **A body is built sharp and round once each, whatever it stands on**: the passes name their faces
/// from the bottom up, so `mid`, standing on `low`, is read by the pass that has made `low`'s rounds,
/// and `top` by the one that has made `mid`'s, none built first without the rounds beneath it. A
/// rounded one is built sharp, for its rounds to read, and round; no more.
#[test]
fn a_body_is_built_sharp_and_round_once_each_whatever_it_stands_on() {
    let text = rounds::pocketed(1, "p := round(r: 0.5mm) whole.pk0\nlow := solid(whole)\nrl := round(r: 0.5mm) low\n\
        mid := solid(low)\nrm := round(r: 0.1mm) mid.low.rl\ntop := solid(mid)\n");
    let tally = Rc::new(Tally::default());
    progress::listen(tally.clone(), || {
        let (e, d) = read(&text);
        assert!(e.ok(), "{d:?}");
        volume(&e.sketch, "top");
    });
    let built = tally.of(Made::Built, |s| ["whole", "low", "mid", "top"].contains(&s));
    let want = [("whole", 2), ("low", 2), ("mid", 2), ("top", 1)].map(|(s, n)| (s.to_string(), n));
    assert_eq!(built, BTreeMap::from(want));
}

/// **A round is lowered once though a later pass draws others before it** (`MemoKey::lowered`): the
/// pass that names the faces of `low`, which stands on `whole`'s rounds, draws `rl`'s regions before
/// `p`'s, written after it, and every region of `p` takes another index; what was lowered over the
/// same stratum under the old one is found.
#[test]
fn a_round_is_lowered_once_though_a_later_pass_draws_others_before_it() {
    let text = rounds::pocketed(1, "low := solid(whole)\nrl := round(r: 0.5mm) low\n\
        p := round(r: 0.5mm) whole.pk0\n");
    let tally = Rc::new(Tally::default());
    progress::listen(tally.clone(), || {
        let (e, d) = read(&text);
        assert!(e.ok(), "{d:?}");
        let of = |s: &str| e.sketch.solids.iter().position(|b| b.name.starts_with(s)).unwrap();
        assert!(of("rl") < of("p#"), "`rl`'s regions are drawn before `p`'s");
        volume(&e.sketch, "low");
    });
    let lowered = tally.of(Made::Lowered, |_| true);
    assert!(["p#", "rl"].iter().all(|r| lowered.keys().any(|s| s.starts_with(r))), "{lowered:?}");
    assert!(lowered.values().all(|&n| n == 1), "{lowered:?}");
}

/// **An export reads the body the drawing has built** (`brep::export`): given another in its place,
/// that is what is exported, where a build from its recipe would be the drawing's own.
#[test]
fn an_export_builds_no_body_the_drawing_has() {
    use gcs_core::brep::{export, props, sweep};
    let (e, d) = read(&pocketed(1));
    assert!(e.ok(), "{d:?}");
    let sk = &e.sketch;
    let at = |name: &str| sk.solid_called(name).unwrap();
    let volume = |name: &str| {
        let say = sweep::Say { stage: &|_| {}, mark: &|_| {} };
        props::volume(&export::exact(sk, at(name), None, None, &say).unwrap().solid)
    };
    let (all, whole) = (volume("all"), volume("whole"));
    assert!(all < whole - 1.0, "{all} of {whole}");
    sk.supply_exact_solid(at("all"), (*sk.exact_solid(at("whole")).unwrap()).clone());
    assert_eq!(volume("all"), whole);
}

/// **A shared operand is held sound once a reading** (#534): each of a pattern's copies leads back
/// through its placement to the one tool, and each tooth space's to the sweep, its rack's tooth and
/// the blank it cuts; read once for the drawing, not once for each copy.  The refusals of every
/// solid are read, and each solid's own soundness once.
#[test]
fn a_shared_operand_is_validated_once_however_many_solids_lead_to_it() {
    for (case, tool, copies) in [
        ("../examples/solid_indexed_pattern.sv", "tool", 6),
        // its sweep rolled through the blank it cuts
        ("../examples/generation/gauged_gear.sv", "space", 20),
    ] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(case);
        let (e, d) = read(&std::fs::read_to_string(path).unwrap());
        assert!(e.ok(), "{case}: {d:?}");
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).settled(), "{case}");
        let shared = sk.solid_called(tool).unwrap() as u32;
        let led = sk.solids.iter().filter(|s| s.operands().contains(&shared)).count();
        assert!(led >= copies, "{case}: {led} solids are placed from `{tool}`");
        let tally = Rc::new(Tally::default());
        progress::listen(tally.clone(), || {
            assert!(gcs_core::program::solid_diagnostics(&sk, &e.map, &e.program).is_empty(), "{case}");
        });
        let read = tally.of(Made::Validated, |_| true);
        assert!(read.contains_key(tool), "{case}: {read:?}");
        assert!(read.values().all(|&n| n == 1), "{case}: {read:?}");
    }
}

/// A drum's two rims rounded, a nose united with it and the corner between them filled: three rounds,
/// none lowered until something reads the solids (#1875).
const DRUM: &str = "\
unit mm
use std
use std.solids (union)
use std.rounds (round)

in std.front {
  sec := step(v: 30mm) (n0 := line) -> step(u: 120mm) (side := line) ->
    step(v: 0mm) (n1 := line) -> step(u: 0mm) (ax := line) -> close
}
in std.top {
  half := step(u: 60mm, v: -50mm) (d0 := line) -> step(v: 50mm) (barrel := line) ->
    step(u: 0mm) (d1 := line) -> step(v: -50mm) (ay := line) -> close
}
drum := solid(std.solids.Revolution(face(half), about: std.y))
nose := solid(std.solids.Revolution(face(sec), about: std.x))
drum.d0 round(r: 25mm) drum.barrel
drum.d1 round(r: 25mm) drum.barrel
body := solid(drum)
nose union body
body.nose round(r: 6mm) body.drum
";

/// **Whether a solid was built is asked of what is remembered alone** (#1875): the note a check ends
/// with lowered and gated every round of the document to say that it had built none.  Counted: no
/// region is lowered, nothing built and nothing validated to say so, nor by `Sketch::built_solid` at
/// any approximation; and once a solid is evaluated it is found, and the note is not made.
#[test]
fn that_no_solid_was_built_is_said_without_lowering_a_round() {
    let e = solved(DRUM);
    let sk = &e.sketch;
    let body = sk.solid_called("body").unwrap();
    let policies = [ApproximationPolicy::Mesh, ApproximationPolicy::Report, ApproximationPolicy::from_unit(0.5)];
    let tally = Rc::new(Tally::default());
    let note = progress::listen(tally.clone(), || {
        for i in 0..sk.solids.len() {
            assert!(policies.iter().all(|&p| sk.built_solid(i, p).is_none()), "{}", sk.solid_name(i));
        }
        gcs_core::report::none_built_text(sk, false)
    });
    assert!(note.is_some_and(|n| n.starts_with("no solid was built")));
    assert!(tally.0.borrow().is_empty(), "{:?}", tally.0.borrow());
    // evaluated, its rounds are lowered, by this count, and it is found
    let built = progress::listen(tally.clone(), || sk.evaluated_solid(body, ApproximationPolicy::Report).unwrap());
    assert!(!tally.of(Made::Lowered, |_| true).is_empty(), "{:?}", tally.0.borrow());
    let found = sk.built_solid(body, ApproximationPolicy::Report).unwrap().unwrap();
    assert!(Rc::ptr_eq(&built, &found));
    assert_eq!(gcs_core::report::none_built_text(sk, false), None);
}

/// `src` elaborated, its model read back from its object file the one stored — the same bytes stored
/// again — and solved to the same bits, its solid `body` built to the same B-rep.
fn read_back_builds_the_same(src: &str, body: &str) -> gcs_core::program::Elaborated {
    use gcs_core::{brep, object};
    let (e, _) = read(src);
    assert!(e.ok(), "{:?}", e.diags);
    let bytes = object::compile(&e, None).unwrap();
    let (back, _) = object::instantiate(&e.program, &bytes).unwrap();
    assert!(object::compile(&back, None).unwrap() == bytes, "the model read back is the one stored");
    let bits = |sk: &Sketch| sk.get_x().iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    let built = |sk: &Sketch| {
        let say = brep::sweep::Say { stage: &|_: &str| {}, mark: &|_| {} };
        let i = sk.solid_called(body).unwrap();
        brep::swept::dump::write(&brep::export::exact(sk, i, None, None, &say).unwrap().solid).unwrap()
    };
    let [first, again] = [e.sketch.clone(), back.sketch.clone()].map(|mut sk| {
        assert!(solve(&mut sk, SolveOpts::default()).settled());
        (bits(&sk), built(&sk))
    });
    assert!(first.0 == again.0, "solved to the same bits");
    assert!(first.1 == again.1, "the same body");
    e
}

/// **A model read back from its object file is the one stored, to the last bit, and builds the
/// same bodies** (#1980): its seeds, where it solves, and every face of its rounded part, though
/// the drawing just elaborated carries the solids its passes built and the one read back none.  A
/// pass solves the seated part a rounding from where the last one does, which is where its faces
/// were read: the solve ends there.
#[test]
fn a_model_read_back_builds_the_bodies_the_first_run_did() {
    let src = "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nuse std.place (seats)\n\
        component Part() {\n  in std.top {\n    plan := step(u: 40mm) (a := line) -> step(v: 30mm) (b := line) ->\n      \
        step(u: 0mm) (c := line) -> step(v: 0mm) (d := line) -> close\n  }\n  \
        body := solid(std.solids.Prism(face(plan), from: 0mm, to: 20mm))\n  body.a round(r: 4mm) body.b\n}\n\
        at := fix((8mm, 726mm, -24mm)) point\npart := Part()\npart seats(turn: 0deg, up: std.y, east: std.x) at\n";
    let e = read_back_builds_the_same(src, "part.body");
    // and the solve ended where the faces were read, so what was built to name them is the drawing's
    let mut sk = e.sketch.clone();
    solve(&mut sk, SolveOpts::default());
    let at = e.sketch.read_at.as_ref().expect("its faces were read");
    for q in sk.frames.iter().flat_map(|f| f.o) {
        assert_eq!(sk.params[q as usize].value.to_bits(), at[q as usize].to_bits());
    }
}

/// **And so of a face family** (#1980): a march a pass began from where its stations started stands
/// for the drawing's own to a solve's rounding, and the turbine blade read back, which has no march,
/// begins it there again: the fillet at the airfoil's foot is one to the bit.  (Without the cooling
/// holes, which cut it after.)
#[test]
fn a_family_read_back_is_stepped_as_the_first_run_stepped_it() {
    let blade = include_str!("../../examples/turbine_blade.sv");
    let (src, _) = blade.split_once("// ---- the cooling holes, drilled").expect("the holes come last");
    read_back_builds_the_same(src, "blade");
}
