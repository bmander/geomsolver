//! **Every pair of an assembly's solids, with no claim written** (#539): what shares material is
//! found, how deep and where, and what only touches is not — held to closed forms, on parts whose
//! faceting could not tell.
use crate::common::lenient::solved;
use gcs_core::clear::{interference, interference_over, Interference};
use gcs_core::model::{Running, Sketch};
use gcs_core::overview::shown_objects;
use std::f64::consts::PI;

const HEAD: &str = "unit mm\nuse std\nuse std.solids (cut)\n";

fn check(sk: &Sketch) -> Interference {
    interference(sk, &shown_objects(sk))
}

/// The names of each pair that shares material, deepest first.
fn overlaps(sk: &Sketch, found: &Interference) -> Vec<[String; 2]> {
    found.overlapping.iter().map(|m| [m.a, m.b].map(|i| sk.solids[i].name.clone())).collect()
}

/// A block `name`, ten square in the front and five deep, its corner at `(x, 0)`.
fn block(name: &str, x: f64) -> String {
    format!("in std.front {{\n{name}a := point\n{name}b := point hint(({}, 0))\n\
        {name}c := point hint(({}, 10))\n{name}d := point hint(({x}, 10))\nfix(({x}, 0)) {name}a\n\
        fix(({}, 0)) {name}b\nfix(({}, 10)) {name}c\nfix(({x}, 10)) {name}d\n}}\n\
        {name} := solid(std.solids.Prism(face({name}a, {name}b, {name}c, {name}d, -> close), \
        from: -5mm, to: 0))\n", x + 10., x + 10., x + 10., x + 10.)
}

/// A shaft of radius `r`, 30 long, through a collar bored at 8, both about one centre.
fn shaft(r: f64) -> String {
    format!("{HEAD}in std.front {{\no := point\nfix((0, 0)) o\nrim := radius(20mm) circle(center: o)\n\
        eye := radius(8mm) circle(center: o)\njournal := radius({r}mm) circle(center: o)\n}}\n\
        collar := solid(std.solids.Prism(face(rim, holes: eye), from: -10mm, to: 0))\n\
        shaft := solid(std.solids.Prism(face(journal), from: -20mm, to: 10mm))\n")
}

#[test]
fn a_pair_that_shares_material_is_found_and_one_that_touches_is_not() {
    // a stands two into b, b touches c face to face, and d stands clear of them all
    let src = format!("{HEAD}{}{}{}{}", block("a", 0.), block("b", 8.), block("c", 18.), block("d", 60.));
    let sk = solved(&src).sketch;
    let found = check(&sk);
    assert_eq!((found.solids.len(), found.pairs(), found.near), (4, 6, 2));
    assert_eq!(overlaps(&sk, &found), [["a", "b"]]);
    assert!(found.undecided.is_empty() && found.unbuilt.is_empty(), "{found:?}");
    // the largest ball in what they share is as wide as the overlap
    let m = &found.overlapping[0];
    assert!((m.depth - 2.).abs() <= 1e-3 + m.within, "{m:?}");
    let at = m.nearest.as_ref().expect("where").at_a;
    assert!(at[0] > 8. && at[0] < 10., "{at:?}");
}

#[test]
fn a_shaft_as_wide_as_its_bore_touches_it_and_one_a_hair_wider_does_not() {
    let sk = solved(&shaft(8.)).sketch;
    let found = check(&sk);
    assert_eq!(found.near, 1);
    assert!(found.clear(), "{found:?}");

    // pressed in, five micrometres on the radius: far under what the facets can tell
    let r = 8.005;
    let sk = solved(&shaft(r)).sketch;
    let found = check(&sk);
    assert_eq!(overlaps(&sk, &found), [["collar", "shaft"]]);
    let m = &found.overlapping[0];
    let want = PI * (r * r - 64.) * 10.;
    let volume = m.volume.expect("read off the exact solids");
    assert!((volume - want).abs() < 1e-6 * want, "{volume} against {want}");
    // the film's two rims are as thin as it is
    assert!((m.depth - 0.005).abs() < 1e-5, "{m:?}");
}

#[test]
fn what_is_found_is_said_deepest_first_with_where_each_solid_is_written() {
    let src = format!("{HEAD}{}{}{}", block("a", 0.), block("b", 9.), block("c", 16.));
    let sk = solved(&src).sketch;
    let found = check(&sk);
    assert_eq!(overlaps(&sk, &found), [["b", "c"], ["a", "b"]]);
    let lines = gcs_core::report::interference_text(&sk, &found, &|i| (i == 0).then(|| "x.sv:9:1".into()));
    assert_eq!(lines[0], "interference: 3 solids, 3 pairs (2 near): 2 sharing material");
    assert!(lines[1].starts_with("  `b` and `c` overlap 3mm deep"), "{lines:?}");
    assert!(lines[2].starts_with("  `a` (x.sv:9:1) and `b` overlap 1mm deep"), "{lines:?}");
    assert!(lines[2].contains("deepest at (9.5, "), "{lines:?}");
    let json = gcs_core::report::interference_json(&sk, &found);
    assert_eq!(json.get("overlapping").expect("the pairs").arr().len(), 2);
}

/// An arm 40 by 6 swung about its end through a post of radius 4 on the diagonal, 25 out each way
/// (`solid_claim.rs`'s), and a peg sunk in the arm that rides with it and never meets the post.
const SWUNG: &str = "\
unit mm
use std
use std.solids (union)
use std.place (vertical, coords, on_u)
use std.motion (turns)
use std.shapes
param t: Angle over (0deg, 90deg)
in std.front {
  construction pivot := vertical line(std.origin, hint((0, 10)))
  length(10mm) pivot
}
in std.top {
  ac := point hint((20, 0))
  ac on_u(d: 20mm) std.top
  arm_r := std.shapes.CenteredRectangle(ac, w: 40mm, h: 6mm)
  pc := point hint((25, 25))
  pc coords(du: 25mm, dv: 25mm) std.top
  post_r := radius(4mm) circle(center: pc)
  ec := point hint((10, 0))
  ec on_u(d: 10mm) std.top
  peg_r := radius(2mm) circle(center: ec)
}
swing := frame
swing turns(1) pivot
fix(value == t) swing
arm := solid(std.solids.Prism(face(arm_r.loop), from: 0mm, to: 5mm))
peg := solid(std.solids.Prism(face(peg_r), from: 4mm, to: 9mm))
post := solid(std.solids.Prism(face(post_r), from: 0mm, to: 5mm))
arm_at := arm at swing
peg_at := peg at swing
";

/// `SWUNG`'s solids that are its assembly: the two that swing and the post.
fn swung(sk: &Sketch) -> Vec<usize> {
    ["arm_at", "peg_at", "post"].map(|n| sk.solids.iter().position(|s| s.name == n)
        .unwrap_or_else(|| panic!("no solid `{n}`"))).to_vec()
}

#[test]
fn a_pair_is_kept_at_its_worst_as_a_parameter_runs() {
    let sk = solved(SWUNG).sketch;
    let (over, solids) = (sk.parameters["t"].clone(), swung(&sk));
    // where it is drawn the arm is well clear of the post
    let rest = interference(&sk, &solids);
    assert!(rest.overlapping.iter().all(|m| sk.solids[m.b].name != "post"), "{rest:?}");

    let found = interference_over(&sk, &over, &solids, &mut |_| {}).expect("followed");
    assert_eq!((found.samples, found.pairs()), (37, 3));
    assert!(found.missed.is_empty() && found.unbuilt.is_empty(), "{found:?}");
    assert!(found.undecided.is_empty(), "{found:?}");
    let post = found.overlapping.iter().find(|w| sk.solids[w.meeting.b].name == "post"
        || sk.solids[w.meeting.a].name == "post").expect("the arm meets the post");
    // in the post through its whole depth, 5, from 42.5deg to 47.5deg
    assert!((42.5..=47.5).contains(&post.at), "{post:?}");
    assert!((post.meeting.depth - 5.).abs() < 0.01 + post.meeting.within, "{post:?}");
    // the closed form: the post reaches the arm while its centre is within 4 of the arm's side
    let meets = |k: usize| (45. - 2.5 * k as f64).to_radians().sin().abs() * 25. * 2f64.sqrt() < 7.;
    assert_eq!(post.samples, (0..=36).filter(|&k| meets(k)).count(), "{post:?}");
    // the peg rides in the arm, as deep at every sample, and is measured once for them all
    let ridden = found.overlapping.iter().find(|w| w.samples == 37).expect("the peg in the arm");
    assert!((ridden.meeting.depth - 1.).abs() < 0.01 + ridden.meeting.within, "{ridden:?}");
    assert_eq!(found.overlapping.len(), 2, "the peg clears the post: {found:?}");

    // a stretch of the interval that ends before they meet
    let clear = interference_over(&sk, &Running::new("t", over.dim, 0., 20.), &solids,
        &mut |_| {}).unwrap();
    assert_eq!(clear.overlapping.len(), 1, "the peg in the arm alone: {clear:?}");

    let lines = gcs_core::report::interference_over_text(&sk, &found, &|_| None);
    let head = "interference over t in (0deg, 90deg), sampled at 37: 3 solids, 3 pairs";
    assert!(lines[0].starts_with(head), "{lines:?}");
    assert!(lines[1].contains("deep") && lines[1].contains(" at t = 4"), "{lines:?}");
    let json = gcs_core::report::interference_over_json(&sk, &found);
    assert_eq!(json.get("overlapping").expect("the pairs").arr().len(), 2);
}

/// A web in a frame the parameter turns (#1371): a slab with an eye, an arm twisted off it by a
/// screw (a region carried over an interval) united with it, on a pin that touches it all round its
/// eye and past a post one of its corners comes to.  All of the web's planes turn and its
/// shape is the same throughout.
const TWISTED: &str = "\
unit mm
use std
use std.solids (union)
use std.motion (screws)
use std.place (coords, seats)
use std.shapes
param t: Angle over (0deg, 90deg)
component Web() {
  in std.top {
    m := std.shapes.CenteredRectangle(std.top.origin, w: 24mm, h: 16mm)
    eye := radius(4mm) circle(center: std.top.origin)
  }
  in std.side {
    j := point hint((-4, 0))
    j coords(du: -4mm, dv: 0mm) std.side
    k := point hint((4, 0))
    k coords(du: 4mm, dv: 0mm) std.side
    l := point hint((4, 2))
    l coords(du: 4mm, dv: 2mm) std.side
    n := point hint((-4, 2))
    n coords(du: -4mm, dv: 2mm) std.side
    edge := line(j, k) -> line(k, l) -> line(l, n) -> line(n, j) -> close
    section := face(edge)
  }
  turning := frame
  turning screws(-240mm) std.x
  arm := solid({ p | some r in (-16deg, -9deg): p in section at(under: turning) r })
  body := solid(std.solids.Prism(face(m.loop, holes: eye), from: 0mm, to: 2mm))
  arm union body
}
in std.top {
  hub := point
  hub coincident std.top.origin
  d := point hint((10, 0))
  east := line(hub, d)
  length(10mm) east
  east angle(t) std.x
  pc := point hint((4, 15.5))
  pc coords(du: 4mm, dv: 15.5mm) std.top
  rim := radius(3mm) circle(center: pc)
  bush := radius(4mm) circle(center: hub)
}
web := Web()
web seats(turn: 0deg, up: std.z, east: east) hub
post := solid(std.solids.Prism(face(rim), from: 1mm, to: 5mm))
pin := solid(std.solids.Prism(face(bush), from: -5mm, to: 6mm))
";

/// How many times each solid's exact B-rep was built.
#[derive(Default)]
struct Built(std::cell::RefCell<std::collections::BTreeMap<String, usize>>);

impl gcs_core::progress::Listener for Built {
    fn begin(&self, _: &gcs_core::progress::Work) {}
    fn end(&self, _: &gcs_core::progress::Work, _: f64, _: f64) {}
    fn made(&self, what: gcs_core::progress::Made, subject: &str) {
        if what == gcs_core::progress::Made::Built {
            *self.0.borrow_mut().entry(subject.to_string()).or_default() += 1;
        }
    }
}

/// **A solid the parameter only moves is built once for the whole sweep** (#1371), whatever it is
/// made of and whichever reading asks: the web, whose arm is a region, by its evaluation, and by
/// its exact B-rep where it touches the pin.  And what is found is what a check with nothing
/// remembered finds where the parameter stands there, each pair said once, when first found.
#[test]
fn a_solid_a_parameter_only_moves_is_built_once_for_the_sweep() {
    let e = solved(TWISTED);
    let sk = e.sketch;
    let over = sk.parameters["t"].clone();
    let solids = ["web.body", "post", "pin"].map(|n| sk.solids.iter()
        .position(|s| s.name == n).unwrap_or_else(|| panic!("no solid `{n}`"))).to_vec();
    let (built, mut first) = (std::rc::Rc::new(Built::default()), Vec::new());
    let found = gcs_core::progress::listen(built.clone(), || {
        sk.caches.clear();
        interference_over(&sk, &over, &solids, &mut |w| first.push(w.clone())).expect("followed")
    });
    assert_eq!(*built.0.borrow(), ["web.body", "post", "pin"].map(|n| (n.to_string(), 1)).into());
    assert!(found.missed.is_empty() && found.unbuilt.is_empty() && found.undecided.is_empty(),
        "{found:?}");
    // the pin touches the web's eye at every sample, and the corner alone meets the post
    assert_eq!(found.overlapping.len(), 1, "{found:?}");
    let w = &found.overlapping[0];
    assert_eq!([w.meeting.a, w.meeting.b], [solids[1].min(solids[0]), solids[1].max(solids[0])]);

    // said once, at the first sample they share material, before the last
    assert_eq!(first.len(), 1, "{first:?}");
    assert!(first[0].at < w.at && first[0].samples == 1, "{first:?}");
    let line = gcs_core::report::interference_first_text(&sk, &over, &first[0], &|_| None);
    assert!(line.starts_with("interference over t: `") && line.contains(" and `")
        && line.contains(" deep") && line.contains(" at t = ") && !line.contains('\n'), "{line}");

    // and where nothing is remembered the same is found: at the first, at the worst, before both
    for (t, deep) in [(first[0].at, Some(&first[0].meeting)), (w.at, Some(&w.meeting)),
                      (first[0].at - 2.5, None)] {
        let mut there = sk.clone();
        gcs_core::follow::stand(&mut there, "t", t).expect("stood");
        there.caches.clear();
        let fresh = interference(&there, &solids);
        assert!(fresh.undecided.is_empty() && fresh.unbuilt.is_empty(), "at {t}: {fresh:?}");
        assert_eq!(fresh.overlapping.len(), usize::from(deep.is_some()), "at {t}: {fresh:?}");
        if let Some(m) = deep {
            let n = &fresh.overlapping[0];
            assert!((m.depth - n.depth).abs() <= m.within + n.within + 1e-9, "at {t}: {m:?} {n:?}");
        }
    }
}

/// **The library's V-twin is a machine whose parts fit** (#539): the disc, both cylinders and both
/// pistons each stand at their own station along the shaft, in front of the plate, so no two of its
/// solids share material and the two rods ride the pin side by side.
#[test]
fn the_vtwin_shares_no_material_between_its_parts() {
    let e = solved(gcs_core::examples::source("vtwin").unwrap());
    let found = check(&e.sketch);
    assert_eq!(found.solids.len(), 7);
    assert!(found.clear(), "{:?} {found:?}", overlaps(&e.sketch, &found));

    // how far along the shaft each stands: the front plane looks along -y, the plate half its
    // thickness (`tp`, 14) either side of it
    let ahead = |name: &str| {
        let i = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i();
        let b = e.sketch.evaluated_solid(i, gcs_core::solid::ApproximationPolicy::Mesh)
            .unwrap_or_else(|why| panic!("{name}: {why}")).world_bounds();
        (-b.hi[1] - 7., -b.lo[1] - 7.)
    };
    // each cylinder on the plate's face, the disc its 1.4 clear of it
    for (name, near) in [("bankL.cyl.body", 0.), ("bankR.cyl.body", 0.), ("crank.disc.body", 1.4)] {
        assert!((ahead(name).0 - near).abs() < 1e-6, "{name}: {:?}", ahead(name));
    }
    // and bank R's rod a rod further out than bank L's: 6
    let out = ahead("bankR.pis.body").1 - ahead("bankL.pis.body").1;
    assert!((out - 6.).abs() < 0.05, "{out}");
}

/// **And the document says so itself** (#49, item 10): each bank its piston clear of its bore, and
/// the assembly the disc clear of the plate and the two cylinders of one another round the whole
/// turn, each a claim that holds.
#[test]
fn the_vtwin_claims_its_parts_apart() {
    use gcs_core::diagnose::{judge_solids, SolidOutcome::{Holds, SampledSuccess}};
    let e = solved(gcs_core::examples::source("vtwin").unwrap());
    let said: Vec<_> = judge_solids(&e.sketch).iter()
        .map(|v| (v.text().to_string(), v.outcome())).collect();
    let claims = [("bankR.pis.body clear(0.25mm) bankR.cyl.body", Holds),
                  ("bankL.pis.body clear(0.25mm) bankL.cyl.body", Holds),
                  ("crank.disc.body clear(1mm) plate.body", Holds),
                  ("bankR.cyl.body clear(10mm) bankL.cyl.body", SampledSuccess)];
    assert_eq!(said.len(), claims.len(), "{said:?}");
    for ((text, outcome), (claim, held)) in said.iter().zip(&claims) {
        assert!(text.contains(claim) && outcome == held, "{text}: {outcome:?}");
    }
}

/// The same all the way round the crank.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: every pair at each sample of a turn")]
fn the_vtwin_shares_no_material_round_its_whole_turn() {
    let e = solved(gcs_core::examples::source("vtwin").unwrap());
    let sk = &e.sketch;
    let found = interference_over(sk, &sk.parameters["t"].clone(), &shown_objects(sk),
        &mut |_| {}).expect("followed");
    assert_eq!((found.samples, found.pairs()), (37, 21));
    assert!(found.clear(), "{found:?}");
}

/// **And the four-cylinder engine's** (#539): the crankcase is arched clear of the throws and the
/// rods' big ends, and every part placed on another touches it and no more.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: 2926 pairs, 225 of them near")]
fn the_engine_shares_no_material_between_its_parts() {
    let e = solved(gcs_core::examples::source("engine").unwrap());
    let found = check(&e.sketch);
    assert_eq!((found.solids.len(), found.pairs()), (77, 2926));
    assert!(found.clear(), "{:?} {found:?}", overlaps(&e.sketch, &found));
}

/// **The crank clears the engine's oil pan round the whole cycle** (#539): the counterweights swing
/// under the shaft, where the pan's step up at the front stands, and at rest none is near it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier: the crank and the pan at 37 samples of a cycle")]
fn the_engines_crank_clears_its_pan_round_the_cycle() {
    let e = solved(gcs_core::examples::source("engine").unwrap());
    let sk = &e.sketch;
    let named: Vec<usize> = shown_objects(sk).into_iter()
        .filter(|&i| ["crank.shaft", "block.pan"].contains(&sk.solid_name(i).as_str())).collect();
    assert_eq!(named.len(), 2);
    let found = interference_over(sk, &sk.parameters["t"].clone(), &named,
        &mut |_| {}).expect("followed");
    assert_eq!((found.samples, found.pairs()), (37, 1));
    assert!(found.clear(), "{found:?}");
}

/// **The check runs a step at a time** (#539): a page's worker steps it between looks at its
/// messages, saying where it stands, and what it comes to is what the check run whole does.
#[test]
fn a_check_is_a_solid_or_a_pair_a_step_and_says_where_it_stands() {
    use gcs_core::clear::{Checked, Checking};
    let src = format!("{HEAD}{}{}{}{}", block("a", 0.), block("b", 8.), block("c", 18.), block("d", 60.));
    let sk = solved(&src).sketch;
    let mut checking = Checking::new(&shown_objects(&sk));
    let (mut said, mut last) = (vec![], -1.);
    while !checking.done() {
        let p = checking.progress(&sk);
        assert!(p.fraction >= last && p.fraction < 1., "{p:?} after {last}");
        last = p.fraction;
        said.push(p.doing);
        checking.step(&sk);
    }
    assert_eq!(said, ["building `a`, solid 1 of 4", "building `b`, solid 2 of 4",
                      "building `c`, solid 3 of 4", "building `d`, solid 4 of 4",
                      "pair 1 of 2: `a` and `b`", "pair 2 of 2: `b` and `c`"]);
    assert_eq!(checking.progress(&sk).fraction, 1.);
    let found = checking.found();
    let Checked::Here(here) = &found else { panic!("where the drawing stands") };
    assert_eq!(format!("{here:?}"), format!("{:?}", check(&sk)));

    // as a page lists it: the report's own words, the solids by index, and where they meet
    let json = gcs_core::report::checked_json(&sk, &found);
    let head = json.get("head").unwrap().as_str().to_string();
    assert_eq!(head, "interference: 4 solids, 6 pairs (2 near): 1 sharing material");
    assert!(!json.get("clear").unwrap().as_bool());
    let rows = json.get("rows").unwrap().arr();
    assert_eq!(rows.len(), 1);
    let row = &rows[0];
    assert_eq!(row.get("kind").unwrap().as_str(), "shared");
    assert!(row.get("said").unwrap().as_str().starts_with("`a` and `b` overlap 2mm deep"));
    let solids: Vec<&str> = row.get("solids").unwrap().arr().iter()
        .map(|i| sk.solids[i.as_i64() as usize].name.as_str()).collect();
    assert_eq!(solids, ["a", "b"]);
}

/// And over a parameter, each pair kept at its worst so far: what a page is told between samples.
#[test]
fn a_check_over_a_parameter_says_its_sample_and_what_it_has_found_so_far() {
    use gcs_core::clear::{Checked, Checking};
    let sk = solved(SWUNG).sketch;
    let (over, solids) = (sk.parameters["t"].clone(), swung(&sk));
    let mut checking = Checking::over(&sk, &over, &solids).unwrap();
    let (mut last, mut early) = (-1., None);
    while !checking.done() {
        let p = checking.progress(&sk);
        assert!(p.fraction >= last && p.fraction < 1., "{p:?} after {last}");
        last = p.fraction;
        if early.is_none() && p.doing.starts_with("t = 25deg (sample 11 of 37), pair") {
            early = Some(checking.found());
        }
        checking.step(&sk);
    }
    let count = |c: &Checked| match c { Checked::Over(s) => s.overlapping.len(), _ => panic!() };
    assert_eq!(count(&early.expect("a sample said")), 1, "the peg in the arm, the post not reached");
    let found = checking.found();
    assert_eq!(count(&found), 2);
    let Checked::Over(swept) = &found else { panic!() };
    assert_eq!(format!("{swept:?}"),
               format!("{:?}", interference_over(&sk, &over, &solids, &mut |_| {}).unwrap()));
    let json = gcs_core::report::checked_json(&sk, &found);
    let at: Vec<f64> = json.get("rows").unwrap().arr().iter()
        .map(|r| r.get("at").unwrap().as_f64()).collect();
    assert!((42.5..=47.5).contains(&at[0]), "{at:?}");
}

/// How each claim about solids of `src` came out, with what it measured.
fn claims(src: &str) -> Vec<(Option<bool>, f64)> {
    let e = solved(src);
    gcs_core::diagnose::judge_solids(&e.sketch).iter()
        .map(|v| (v.holds(), v.measured().unwrap_or(f64::NAN))).collect()
}

/// **A clearance below none is a press fit** ([0.299], #539): the shaft may stand that deep in the
/// collar and no deeper, read off the exact solids, whose facets are off by many times the press.
/// The pair is then no finding of the check, and is one again where the shaft is pressed deeper.
#[test]
fn a_press_the_drawing_claims_is_no_interference() {
    let pressed = |r: f64, claim: &str| format!("{}{claim}\n", shaft(r));
    for claim in ["claim shaft clear(-0.03mm) collar", "claim collar clear(-0.03mm) shaft"] {
        let judged = claims(&pressed(8.02, claim));
        assert_eq!(judged[0].0, Some(true), "{claim}");
        assert!((judged[0].1 + 0.02).abs() < 1e-6, "{claim}: {judged:?}");
        let found = check(&solved(&pressed(8.02, claim)).sketch);
        assert!(found.clear(), "{claim}: {found:?}");
        assert_eq!((found.near, found.claimed), (1, 1));

        let judged = claims(&pressed(8.05, claim));
        assert_eq!(judged[0].0, Some(false), "{claim}");
        assert!((judged[0].1 + 0.05).abs() < 1e-6, "{claim}: {judged:?}");
        let e = solved(&pressed(8.05, claim));
        let found = check(&e.sketch);
        assert_eq!((overlaps(&e.sketch, &found).len(), found.claimed), (1, 0), "{claim}");
    }
    // pressed as deep as is claimed, apart, and touching: each holds
    for r in [8.03, 7.9, 8.0] {
        assert_eq!(claims(&pressed(r, "claim shaft clear(-0.03mm) collar"))[0].0, Some(true), "{r}");
    }
    let e = solved(&pressed(8.02, "claim shaft clear(-0.03mm) collar"));
    let said = gcs_core::report::interference_text(&e.sketch, &check(&e.sketch), &|_| None);
    assert_eq!(said, ["interference: 2 solids, 1 pair (1 near): 1 sharing material, as claimed"]);
}

/// **It is the first solid's points in the second**: a pin of radius 2 through a plate 10 thick
/// has points 5 deep in it, midway, and no point of the plate is more than 2 deep in the pin.
#[test]
fn a_press_is_read_of_the_first_solid_in_the_second() {
    let src = |claim: &str| format!("{HEAD}in std.front {{\no := point\nfix((0, 0)) o\n\
        rim := radius(20mm) circle(center: o)\nj := radius(2mm) circle(center: o)\n}}\n\
        plate := solid(std.solids.Prism(face(rim), from: -10mm, to: 0))\n\
        pin := solid(std.solids.Prism(face(j), from: -20mm, to: 10mm))\n{claim}\n");
    assert_eq!(claims(&src("claim plate clear(-2.1mm) pin"))[0].0, Some(true));
    assert_eq!(claims(&src("claim plate clear(-1.9mm) pin"))[0].0, Some(false));
    assert_eq!(claims(&src("claim pin clear(-2.1mm) plate"))[0].0, Some(false));
    assert_eq!(claims(&src("claim pin clear(-5.1mm) plate"))[0].0, Some(true));
}

/// **And over a cycle**: the arm swings through the post 5 deep, more than is claimed, so the pair
/// is listed; the peg pressed in the arm is carried with it and is as claimed at every sample.
#[test]
fn a_press_is_held_to_its_claim_at_every_sample() {
    let deep = "claim peg_at clear(-6mm) arm_at\n";
    let sk = solved(&format!("{SWUNG}{deep}")).sketch;
    let mut told = vec![];
    let found = interference_over(&sk, &sk.parameters["t"].clone(), &swung(&sk),
                                  &mut |w| told.push([w.meeting.a, w.meeting.b])).unwrap();
    assert_eq!(found.claimed, 1);
    // nor is it told of as it is found (#1371)
    assert_eq!(told, found.overlapping.iter().map(|w| [w.meeting.a, w.meeting.b]).collect::<Vec<_>>());
    let names = |m: &gcs_core::clear::Meeting| [m.a, m.b].map(|i| sk.solids[i].name.clone());
    assert!(found.overlapping.iter().all(|w| names(&w.meeting) != ["arm_at", "peg_at"]
        && names(&w.meeting) != ["peg_at", "arm_at"]), "{found:?}");
    assert_eq!(found.overlapping.len(), 1);
}

/// **A press claim and a clearance read finer agree** (#904 A17, [0.299]): half a micron either
/// side of the bore is inside what the facets stray.  Standing clear, `clear(0mm)` is settled by
/// the closed form of two coaxial cylinders (#1372); sharing material, which that form does not
/// read, by meshing the two again finer; and a press claim by the exact solids.  Whatever stands
/// clear is as shallow as any press, and what shares material is held to the depth it is claimed.
#[test]
fn a_press_claim_agrees_with_a_clearance_read_finer() {
    let read = |r: f64, gap: &str| {
        let e = solved(&format!("{}claim shaft clear({gap}) collar\n", shaft(r)));
        let v = gcs_core::diagnose::judge_solids(&e.sketch).remove(0);
        let finer = v.poses()[0].evaluation().unwrap().finer().is_some();
        (v.holds(), finer)
    };
    let cases = [
        (7.9995, "0mm", true, false),
        (7.9995, "-0.001mm", true, false),
        (7.9995, "-0.0002mm", true, false),
        (8.0005, "0mm", false, true),
        (8.0005, "-0.001mm", true, false),
        (8.0005, "-0.0002mm", false, false),
    ];
    let found: Vec<_> = cases.iter().map(|c| read(c.0, c.1)).collect();
    let wanted: Vec<_> = cases.iter().map(|c| (Some(c.2), c.3)).collect();
    assert_eq!(found, wanted);
}
