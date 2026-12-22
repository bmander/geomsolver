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

use crate::common::lenient::read;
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
    // and each body is built once for each state of the drawing it is in: `whole` in the first
    // pass (its pockets sharp, `all`'s stock), once as the stratum its pockets' rounds read and
    // once with them, going on from it — read from there by every build of `all` after — and `all`
    // once in the first pass (the plate with its pockets sharp), once with the pockets' rounds
    // (the stratum its own rounds read, the same in the next pass and where the drawing solves)
    // and once with its rounds — never again for an asker that reads the same (#994)
    let built = tally.of(Made::Built, |s| s == "whole" || s == "all");
    assert_eq!(built.get("whole"), Some(&3), "{built:?}");
    assert_eq!(built.get("all"), Some(&3), "{built:?}");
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
