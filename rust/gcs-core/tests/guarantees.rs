//! **What the language promises of every document** (#61 §3), held over the library's: laws, each
//! a property of any document at all, where a feature's own tests hold what it does.  The laws of
//! the solver — a drawing turned, scaled, written in another order of points — are `laws.rs`'s
//! and `order.rs`'s.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use gcs_core::constraints::{Arg, CKind};
use gcs_core::model::{EntKind, EntRef, Origin, Sketch, SolidDef};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::rng::Rng;
use gcs_core::syntax::{self, Program, Stmt, StmtKind};
use gcs_core::system::System;
use gcs_core::{decompose, diagnose, edit, fmath, modules, par, solve};

/// A document parsed, and linked to the modules beside it.
pub(crate) fn linked(text: &str, name: &str, dir: &Path) -> Program {
    let (mut prog, errors) = syntax::parse(text);
    assert!(errors.is_empty(), "{name}: {}", errors[0].message);
    let missing = modules::link(&mut prog, &mut |m: &str| fixtures::module_beside(dir, name, m));
    assert!(missing.is_empty(), "{name}: {}", missing[0].message);
    prog
}

/// A document's statements put in another order, every body's on its own: the document's, its
/// components', its blocks' and its sets', and those of every module it reads.
fn shuffled(prog: &Program, seed: u32) -> Program {
    fn stir(body: &mut [Stmt], rng: &mut Rng) {
        for i in (1..body.len()).rev() {
            body.swap(i, rng.int(i + 1));
        }
        for st in body {
            match &mut st.kind {
                StmtKind::Block(b) => stir(&mut b.body, rng),
                StmtKind::Set(s) => stir(&mut s.lit.body, rng),
                _ => {}
            }
        }
    }
    let mut prog = prog.clone();
    let mut rng = Rng::new(seed);
    for c in &mut prog.components {
        stir(&mut c.body, &mut rng);
        if let Some(set) = &mut c.set {
            stir(&mut set.body, &mut rng);
        }
    }
    prog
}

/// Where everything the document names stands: a point in space, anything else by its numbers.
fn numbers(e: &Elaborated, sk: &Sketch) -> BTreeMap<String, Vec<f64>> {
    let mut out = BTreeMap::new();
    for (r, names) in &e.map.names {
        let at = match r.kind {
            EntKind::Point => sk.world_point(r.i()).to_vec(),
            _ => sk.own_params(*r).iter().map(|&p| sk.params[p as usize].value).collect(),
        };
        out.extend(names.iter().filter(|n| !n.contains('#')).map(|n| (n.clone(), at.clone())));
    }
    out
}

/// The documents whose one point with no seed is held on a line, so that it starts where it was
/// scattered along it and is not `SourceMap::unseeded`.
const UNSEEDED: &[&str] = &["sundial/horizontal.sv", "sundial/polar.sv"];

/// The documents that leave points unseeded and have several answers: which one the search comes to
/// is chosen by nothing written, nor whether it comes to one, so only how it reads is compared.
const SEVERAL: &[&str] = &["spiral_bevel/meshing_problem.sv"];

/// How many points, lines, circles, arcs, solids and stated relations a drawing holds.  A point
/// nothing names, draws or relates is no part of it: a set's body is applied to one wherever a
/// solid reads the set (`#probe`).  Nor is a row the language derives of an entity, made where
/// something first reads it.
fn holds(e: &Elaborated) -> [usize; 6] {
    let sk = &e.sketch;
    let mut read: BTreeSet<EntRef> = e.map.names.keys().copied().collect();
    let drawn = (0..sk.lines.len()).map(EntRef::line)
        .chain((0..sk.circles.len()).map(EntRef::circle))
        .chain((0..sk.arcs.len()).map(EntRef::arc))
        .chain((0..sk.splines.len()).map(|i| EntRef::new(EntKind::Spline, i)))
        .chain((0..sk.frames.len()).map(EntRef::frame));
    read.extend(drawn.flat_map(|d| sk.children(d)));
    for c in &sk.constraints {
        read.extend(c.args.iter().filter_map(|a| match a {
            Arg::Ent(r) => Some(*r),
            _ => None,
        }));
    }
    let points = read.iter().filter(|r| r.kind == EntKind::Point).count();
    let stated = sk.constraints.iter().filter(|c| c.origin == Origin::Stated).count();
    [points, sk.lines.len(), sk.circles.len(), sk.arcs.len(), sk.solids.len(), stated]
}

/// `holds`, of the solids those the document names: a block over a body's faces makes a solid that
/// has no name for each pair that meets, which is asked of the body as it is drawn.
fn named(e: &Elaborated) -> [usize; 6] {
    let mut all = holds(e);
    all[4] = e.map.names.keys().filter(|r| r.kind == EntKind::Solid).count();
    all
}

/// `text` with each of its words `words` holds written as it says.
pub(crate) fn respelt(text: &str, words: &BTreeMap<String, String>) -> String {
    let word = |c: char| c.is_alphanumeric() || c == '_';
    let (mut out, mut rest) = (String::new(), text);
    while let Some(at) = rest.find(word) {
        let len = rest[at..].find(|c| !word(c)).unwrap_or(rest.len() - at);
        let w = &rest[at..at + len];
        out.push_str(&rest[..at]);
        out.push_str(words.get(w).map_or(w, String::as_str));
        rest = &rest[at + len..];
    }
    out + rest
}

/// What two readings of a document differ by, or `None`: what is said of it, what it holds,
/// whether it solves and where everything it names comes to stand.
fn differ(name: &str, a: &Elaborated, b: &Elaborated) -> Option<String> {
    // where a point nothing seeds starts is its creation order's (`program::scatter`), and so is
    // whatever is seeded from one; every other start is the document's, whatever its order
    let scattered = !a.map.unseeded.is_empty() || UNSEEDED.contains(&name);
    differ_from(name, a, b, &BTreeMap::new(), scattered)
}

/// `differ`, of a document whose statements stand in the order they stood in: every point starts
/// where it did.  `b` writes each name of `a`'s that `spelt` holds as it says.
pub(crate) fn differ_in_order(
    name: &str, a: &Elaborated, b: &Elaborated, spelt: &BTreeMap<String, String>,
) -> Option<String> {
    differ_from(name, a, b, spelt, false)
}

/// `differ`, the starts of a `scattered` document's points the order's to choose.
fn differ_from(
    name: &str, a: &Elaborated, b: &Elaborated, spelt: &BTreeMap<String, String>,
    scattered: bool,
) -> Option<String> {
    let back: BTreeMap<String, String> =
        spelt.iter().map(|(x, y)| (y.clone(), x.clone())).collect();
    let numbers_of_b = |sk: &Sketch| -> BTreeMap<String, Vec<f64>> {
        numbers(b, sk).into_iter().map(|(n, v)| (respelt(&n, &back), v)).collect()
    };
    let said = |e: &Elaborated| {
        let mut codes: Vec<String> =
            e.diags.iter().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
        codes.sort();
        codes
    };
    let (sa, sb) = (said(a), said(b));
    if sa.iter().map(|m| &m[..4]).ne(sb.iter().map(|m| &m[..4])) {
        let new: Vec<_> = sb.iter().filter(|m| !sa.contains(m)).take(3).collect();
        let gone: Vec<_> = sa.iter().filter(|m| !sb.contains(m)).take(3).collect();
        return Some(format!("says {new:?} and not {gone:?}"));
    }
    if holds(a) != holds(b) {
        return Some(format!("holds {:?} and not {:?}", holds(b), holds(a)));
    }
    let (mut ka, mut kb) = (a.sketch.clone(), b.sketch.clone());
    if !scattered {
        if let Some(m) = moved(&numbers(a, &a.sketch), &numbers_of_b(&b.sketch)) {
            return Some(format!("starts otherwise: it {m}"));
        }
    }
    if SEVERAL.contains(&name) {
        return None;
    }
    // each is solved from its own start, as whoever wrote it in that order would see it solved
    // (one starting where another order does hid two orders of benchy that did not solve), but
    // where the start is no statement's: that one's points are put where the first's were
    if scattered {
        start_as(&mut kb, b, a, &back);
    }
    let ra = solve::solve(&mut ka, Default::default());
    let rb = solve::solve(&mut kb, Default::default());
    if ra.success != rb.success {
        let why = if ra.success { rb.message } else { ra.message };
        return Some(format!("solves: {} and not {} ({why})", rb.success, ra.success));
    }
    if !ra.success {
        return None; // where a search that finds nothing ends is no drawing
    }
    // (the claims about solids enter neither count, and an assembly's are gigabytes of bodies built)
    let free = |sk: &mut Sketch| {
        let opts = diagnose::DiagnoseOptions { solid_claims: false, ..Default::default() };
        let d = diagnose::diagnose(sk, opts);
        (d.dof, d.over.len())
    };
    let (fa, fb) = (free(&mut ka), free(&mut kb));
    if fa != fb {
        return Some(format!("has {fb:?} freedoms and surpluses and not {fa:?}"));
    }
    let (na, nb) = (numbers(a, &ka), numbers_of_b(&kb));
    // (what two curves share has its own name of whichever is read first, and answers to both)
    let lost = |x: &BTreeMap<String, Vec<f64>>, y: &BTreeMap<String, Vec<f64>>, e: &Elaborated| {
        x.keys().find(|n| !y.contains_key(*n)
            && !e.map.read_through(&respelt(n, spelt)).iter()
                .any(|(_, to)| y.contains_key(&respelt(to, &back)))).cloned()
    };
    if let Some(name) = lost(&na, &nb, b).or_else(|| lost(&nb, &na, a)) {
        return Some(format!("names `{name}` in one order alone"));
    }
    // (a mesh numbered otherwise reads a deflection to its own error; and where the drawing both
    // moves and holds a surplus, the row set aside on the way says where along the motion it stops)
    if over_a_mesh(a) || (fa.0 > 0 && fa.1 > 0) {
        return None;
    }
    moved(&na, &nb)
}

/// The first name two readings put in two places, to the size of the drawing, which its largest
/// number says.
fn moved(a: &BTreeMap<String, Vec<f64>>, b: &BTreeMap<String, Vec<f64>>) -> Option<String> {
    let size = a.values().flatten().fold(1.0f64, |m, v| m.max(v.abs()));
    a.iter().find_map(|(name, v)| {
        let w = b.get(name)?;
        let near = v.len() == w.len()
            && v.iter().zip(w).all(|(x, y)| (x - y).abs() <= 1e-6 * size);
        (!near).then(|| format!("puts `{name}` at {w:?} and not {v:?}"))
    })
}

/// `sk`, the drawing `e` elaborated, started where `from`'s stands: every number of what both
/// name, the keys the source cannot write among them, a name of `e`'s respelt by `back`.
fn start_as(sk: &mut Sketch, e: &Elaborated, from: &Elaborated, back: &BTreeMap<String, String>) {
    let named: BTreeMap<&String, _> =
        from.map.names.iter().flat_map(|(r, ns)| ns.iter().map(move |n| (n, *r))).collect();
    for (r, names) in &e.map.names {
        let Some(&was) = names.iter().find_map(|n| named.get(&respelt(n, back))) else { continue };
        for (p, q) in sk.own_params(*r).into_iter().zip(from.sketch.own_params(was)) {
            sk.params[p as usize].value = from.sketch.params[q as usize].value;
        }
    }
}

/// What each document is held to: its name, and its reading as written.
pub(crate) type Law = fn(&str, &Program, &Elaborated) -> Option<String>;

/// The documents whose elaboration, solve or diagnosis takes seconds, held in the slow tier.
pub(crate) const HEAVY: &[&str] = &[
    "benchy/benchy.sv", "box_barge.sv", "conrod/rod.sv", "differential/casting.sv",
    "differential/differential.sv", "engine.sv",
    "hub_motor/hub_motor.sv", "hydrostatics/centre_of_mass.sv", "hydrostatics/cylinder.sv",
    "hydrostatics/equilibrium.sv", "hydrostatics/heeled_wedge.sv", "hypoid_drive/drive.sv",
    "rates/front.sv",
    "rear_axle/halfshaft/halfshaft.sv", "rear_axle/mounts/mounts.sv",
    "rear_axle/propshaft/propshaft.sv", "rear_axle/subframe/frame.sv",
    "rear_axle/subframe/subframe.sv", "rear_axle/wheel_end/knuckle.sv",
    "rear_axle/wheel_end/wheel_end.sv",
    "rounds/bores.sv", "rounds/bracket.sv", "rounds/casting.sv", "rounds/composed.sv",
    "rounds/frustum.sv", "rounds/pocket.sv", "rounds/rim.sv", "rounds/slot.sv",
    "rounds/stock.sv", "shaft_drive/drive.sv", "shaft_drive/mesh.sv", "shaft_drive/planetary.sv",
    "sized_conrod.sv", "sized_plank.sv", "spiral_bevel/hypoid.sv",
    "spiral_bevel/meshing_problem.sv", "turbine_blade.sv",
];

pub(crate) fn examples() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../examples")
}

/// Every document under `rust/examples/` that `heavy` picks held to a law, each that breaks it
/// said (but `every_example::WHOLE`, which says why).
fn held(heavy: bool, law: Law) {
    held_of(|_, name| HEAVY.contains(&name) == heavy, law);
}

/// A quarter of the documents that are not heavy: a law's sample in the fast tier, where every
/// document takes it past a few seconds.
pub(crate) fn sampled(at: usize, name: &str) -> bool {
    at % 4 == 0 && !HEAVY.contains(&name)
}

/// `held`, over the documents `pick` takes by their place in the library and their name.
pub(crate) fn held_of(pick: impl Fn(usize, &str) -> bool, law: Law) {
    let root = examples();
    let mut files = Vec::new();
    crate::every_example::sources(&root, &mut files);
    let named: Vec<_> = files.into_iter().map(|path| {
        (path.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/"), path)
    }).collect();
    for name in HEAVY {
        assert!(named.iter().any(|(n, _)| n == name), "no such document: {name}");
    }
    let picked: Vec<_> = named.into_iter().enumerate()
        .filter(|(at, (n, _))| n != crate::every_example::WHOLE && pick(*at, n))
        .map(|(_, d)| d).collect();
    assert!(!picked.is_empty());
    let broken: Vec<String> = par::map(&picked, |(name, path)| {
        let text = std::fs::read_to_string(path).unwrap();
        let prog = linked(&text, name, path.parent().unwrap());
        let e = elaborate(&prog);
        assert!(e.errors().next().is_none(), "{name} does not elaborate");
        law(name, &prog, &e).map(|why| format!("{name}: it {why}"))
    }).into_iter().flatten().collect();
    assert!(broken.is_empty(), "{}", broken.join("\n"));
}

/// **A document is a set of statements** (P2): written in any order, in the document, its
/// components, its blocks and its modules, it says the same of itself, holds the same things, and
/// solves to the same drawing.
fn any_order(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    // (from their own starts benchy's orders 14 and 15 did not solve while its planes were placed by
    // one search)
    let seeds: &[u32] = match name {
        "benchy/benchy.sv" => &[1, 2, 14, 15],
        _ if HEAVY.contains(&name) => &[1, 2],
        _ => &[1],
    };
    seeds.iter().find_map(|&seed| {
        let other = elaborate(&shuffled(prog, seed));
        differ(name, e, &other).map(|why| format!("{why}, shuffled by {seed}"))
    })
}

#[test]
fn a_document_reads_the_same_in_any_order() {
    held(false, any_order);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: the documents of `HEAVY`")]
fn a_heavy_document_reads_the_same_in_any_order() {
    held(true, any_order);
}

/// The hypoid pair's layout is one solution whatever order it is written in: it solves, and the
/// level line its pinion's axis stands square to points the way the document says.
#[test]
fn the_hypoid_drive_is_laid_out_alike_in_any_order() {
    let name = "hypoid_drive/drive.sv";
    let path = examples().join(name);
    let prog = linked(&std::fs::read_to_string(&path).unwrap(), name, path.parent().unwrap());
    let square = |prog: &Program| {
        let e = elaborate(prog);
        let mut sk = e.sketch.clone();
        let r = solve::solve(&mut sk, Default::default());
        assert!(r.success, "{}", r.message);
        numbers(&e, &sk)["pair.pinion_cone.square"].clone()
    };
    let as_written = square(&prog);
    for seed in 1..=12 {
        let other = square(&shuffled(&prog, seed));
        let apart = as_written.iter().zip(&other).any(|(a, b)| (a - b).abs() > 1e-6);
        assert!(!apart, "shuffled by {seed}: {other:?} and not {as_written:?}");
    }
}

/// **A solve written back is where the drawing was solved** (§6.4): the source it gives differs
/// in its seeds alone, elaborates to the drawing as solved and solves where that stood; and
/// written back again with nothing moved it is the same text.
fn written_back(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    let mut sk = e.sketch.clone();
    if !solve::solve(&mut sk, Default::default()).success {
        return None;
    }
    let text = edit::commit_seeds(e, &sk, prog).text;
    let path = examples().join(name);
    let again = linked(&text, name, path.parent().unwrap());
    let e2 = elaborate(&again);
    if let Some(d) = e2.errors().next() {
        return Some(format!("does not read written back: {}", d.message));
    }
    let (was, now) = (stated(e), stated(&e2));
    if was != now {
        let other = was.1.iter().zip(&now.1).find(|(x, y)| x != y);
        return Some(format!("states {:?} and not {:?} written back: {other:?}", now.0, was.0));
    }
    if let Some(text) = shared(e, prog).into_iter().zip(shared(e, &again)).find(|(a, b)| a != b) {
        return Some(format!("writes one instance's pose over every one's: {text:?}"));
    }
    // (a seed read off a point that nothing seeds is carried over a bound by where that one starts)
    if SEVERAL.contains(&name) {
        return None;
    }
    let same = edit::commit_seeds(&e2, &e2.sketch, &again).text;
    let apart = text.lines().zip(same.lines()).find(|(a, b)| !reads_alike(a, b));
    if let Some((a, b)) = apart {
        return Some(format!("writes `{b}` back over `{a}` with nothing moved"));
    }
    let mut sk2 = e2.sketch.clone();
    if !solve::solve(&mut sk2, Default::default()).success {
        return Some("does not solve from where it was solved".into());
    }
    // a driving deflection is read over a mesh laid out where the solve starts, so two starts
    // solve it to that mesh's accuracy and no further
    if over_a_mesh(e) {
        return None;
    }
    moved(&each(e, &sk), &each(&e2, &sk2)).map(|m| format!("written back, {m}"))
}

/// **A drag let go is kept, or said not to be** (§6.4): each named point of the document dragged
/// aside, and the source its release writes read again.  Either the drawing stands where it was
/// left, or the release said what of it is not kept (`edit::let_go`); never silence, and never a
/// sentence over a drawing that is all there.
fn dragged_and_kept(name: &str, e: &Elaborated, most: usize) -> Option<String> {
    // (a scatter's start is its creation order's, and a mesh's its own: see `written_back`)
    if SEVERAL.contains(&name) || over_a_mesh(e) {
        return None;
    }
    let mut stood = e.sketch.clone();
    if !solve::solve(&mut stood, Default::default()).success {
        return None;
    }
    let movable: BTreeSet<u32> =
        diagnose::movable(&mut stood.clone(), diagnose::NUMERIC_MAX).into_iter().collect();
    // one point of each statement, the first the diagnosis finds free: its copies are alike
    let mut seen = BTreeSet::new();
    let points: Vec<EntRef> = e.map.of_entity.iter()
        .filter(|(r, _)| r.kind == EntKind::Point && stood.points[r.i()].z.is_none())
        .filter(|(r, _)| stood.point_params(r.i()).iter().any(|p| movable.contains(p)))
        .filter(|(_, site)| seen.insert(site.stmt)).map(|(r, _)| *r).collect();
    let was: Vec<f64> = stood.params.iter().map(|p| p.value).collect();
    let step = 0.03 * stood.extent();
    let path = examples().join(name);
    points.into_iter().take(most).find_map(|r| {
        let mut sk = stood.clone();
        let [x, y] = sk.point_params(r.i()).map(|p| sk.params[p as usize].value);
        let mut drag = decompose::PlanDrag::new(&sk, r.i(), x, y, None, 0.05);
        for k in 1..=4 {
            let t = step * k as f64 / 4.0;
            drag.move_to(&mut sk, None, x + t, y + 0.6 * t);
        }
        drag.end();
        // (a drag that came to no drawing leaves none to be read back)
        if !solve::solve(&mut sk, Default::default()).success {
            return None;
        }
        let what = e.map.said(r).unwrap_or_else(|| format!("{r:?}"));
        let edit = edit::let_go(e, &sk, &was);
        let again = elaborate(&linked(&edit.text, name, path.parent().unwrap()));
        let mut read = again.sketch.clone();
        if !solve::solve(&mut read, Default::default()).success {
            return Some(format!("does not solve let go of `{what}`"));
        }
        let apart = moved(&each(e, &sk), &each(&again, &read));
        match (apart, edit.unkept) {
            (Some(m), None) => Some(format!("says nothing let go of `{what}`, and read again {m}")),
            (None, Some(s)) => Some(format!("says of `{what}`, let go: {s}; and it is kept")),
            _ => None,
        }
    })
}

/// `numbers`, of every copy a block makes as well, which no name says apart from the rest.
fn each(e: &Elaborated, sk: &Sketch) -> BTreeMap<String, Vec<f64>> {
    let all = |r: EntRef| match r.kind {
        EntKind::Point => sk.world_point(r.i()).to_vec(),
        _ => sk.own_params(r).iter().map(|&p| sk.params[p as usize].value).collect(),
    };
    e.map.said_each().into_iter().map(|(r, n)| (n, all(r))).collect()
}

#[test]
fn a_drag_let_go_is_kept_or_said_not_to_be() {
    // each drag a document read and solved again
    held(false, |name, _, e| dragged_and_kept(name, e, 6));
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: every point, and `HEAVY`'s")]
fn every_drag_let_go_is_kept_or_said_not_to_be() {
    held_of(|_, _| true, |name, _, e| {
        dragged_and_kept(name, e, if HEAVY.contains(&name) { 3 } else { usize::MAX })
    });
}

/// **A frame of a drag's bodies stands** (#1714): every row of the document holds after it.
/// A finished drawing hardly moves, so each of `most` of its rows in turn is let go of, as a claim,
/// and what that frees is pulled a little way and a long one.
fn bodies_stand(name: &str, e: &Elaborated, most: usize) -> Option<String> {
    if over_a_mesh(e) {
        return None;
    }
    let mut stood = e.sketch.clone();
    if !solve::solve(&mut stood, Default::default()).success {
        return None;
    }
    let rows: Vec<usize> = (0..stood.constraints.len())
        .filter(|&i| {
            let c = &stood.constraints[i];
            c.states_rows() && matches!(c.kind, CKind::Distance | CKind::Angle | CKind::Radius
                | CKind::Coincident | CKind::Level)
        })
        .collect();
    for &row in rows.iter().step_by((rows.len() / most).max(1)) {
        let mut sk = stood.clone();
        sk.constraints[row].claim = true;
        if !solve::solve(&mut sk, Default::default()).success {
            continue;
        }
        let movable: BTreeSet<u32> =
            diagnose::movable(&mut sk.clone(), diagnose::NUMERIC_MAX).into_iter().collect();
        let free: Vec<usize> = (0..sk.points.len())
            .filter(|&p| sk.points[p].z.is_none())
            .filter(|&p| sk.point_params(p).iter().any(|q| movable.contains(q)))
            .collect();
        for &p in free.iter().step_by((free.len() / 4).max(1)) {
            for (way, reach) in [(0.54, 0.05), (3.6, 0.4)] {
                let mut at = sk.clone();
                let (x, y) = at.point_xy(p);
                let mut drag = decompose::PlanDrag::new(&at, p, x, y, None, 0.05);
                for k in 1..=8 {
                    // (what the plain drag comes to is its own solve's to say)
                    if !drag.usable() {
                        break;
                    }
                    let t = reach * sk.extent() * k as f64 / 8.0;
                    let (tx, ty) = (x + t * fmath::cos(way), y + t * fmath::sin(way));
                    let said = drag.move_to(&mut at, None, tx, ty);
                    let mut sys = System::new(&at);
                    let z = sys.z0(&at);
                    let off = sys.max_relative_residual(&z);
                    if drag.usable() && !(off < 1e-6) {
                        let what = &stood.constraints[row];
                        return Some(format!("is off by {off:.1e} at frame {k} of point {p} pulled \
                                             {reach} at {way}, row {row} ({:?}) let go of: {}",
                                            what.kind, said.message));
                    }
                }
            }
        }
    }
    None
}

#[test]
fn a_frame_of_a_drags_bodies_stands() {
    held_of(sampled, |name, _, e| bodies_stand(name, e, 6));
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier: every document that is not heavy")]
fn every_frame_of_a_drags_bodies_stands() {
    held(false, |name, _, e| bodies_stand(name, e, 12));
}

/// Whether a deflection drives the drawing, read over a mesh of where the solve starts.
fn over_a_mesh(e: &Elaborated) -> bool {
    e.sketch.constraints.iter().any(|c| c.kind == CKind::Deflection && !c.claim)
}

/// The text of each statement of the document that more than one instance path reaches, as
/// `prog` has it.  (A `ring`'s copies are turns of its first, whose pose is the one there is.)
fn shared(e: &Elaborated, prog: &Program) -> Vec<String> {
    fn own<'a>(body: &'a [Stmt], out: &mut Vec<&'a Stmt>) {
        for st in body {
            match &st.kind {
                StmtKind::Block(b) if b.kind == syntax::BlockKind::Ring => {}
                StmtKind::Block(b) => own(&b.body, out),
                _ => out.push(st),
            }
        }
    }
    let mut paths: BTreeMap<_, BTreeSet<String>> = BTreeMap::new();
    for site in e.map.names.keys().filter_map(|r| e.map.site_of(*r)) {
        paths.entry(site.stmt).or_default().insert(format!("{:?}", site.path));
    }
    let mut written = Vec::new();
    for c in prog.components.iter().filter(|c| c.module.is_none()) {
        own(&c.body, &mut written);
    }
    written.into_iter().filter(|st| paths.get(&st.id).is_some_and(|p| p.len() > 1))
        .map(|st| st.span.slice(prog.text()).to_string()).collect()
}

/// Whether two lines are the same text, their numbers the same to round-off: a seed is worked out
/// from what the drawing holds (an axis's place its foot), so it is written back to the last bit
/// or the one beside it.
fn reads_alike(a: &str, b: &str) -> bool {
    let parts = |line: &str| -> Vec<String> {
        let mut out: Vec<String> = vec![String::new()];
        let digit = |c: char| c.is_ascii_digit() || c == '.' || c == '-';
        for c in line.chars() {
            if out.last().and_then(|w| w.chars().last()).is_some_and(|p| digit(p) != digit(c)) {
                out.push(String::new());
            }
            out.last_mut().unwrap().push(c);
        }
        out
    };
    let (a, b) = (parts(a), parts(b));
    a.len() == b.len() && a.iter().zip(&b).all(|(x, y)| {
        x == y || matches!((x.parse::<f64>(), y.parse::<f64>()), (Ok(x), Ok(y))
            if (x - y).abs() <= 1e-9 * (1.0 + x.abs()))
    })
}

/// What a document states, each relation by what it is and what it is of, and how much it draws
/// (`holds`).
fn stated(e: &Elaborated) -> ([usize; 6], Vec<String>) {
    let sk = &e.sketch;
    // (a number written over an unknown is what it says, not what the unknown's seed makes it, and
    // a slot of a contact's own is where it is minted, which nothing written says)
    let said = |a: &Arg| match a {
        Arg::Expr(x) => x.text.clone(),
        Arg::Param(_) => "its own".into(),
        Arg::Ent(r) => e.map.name_of(*r).cloned().unwrap_or_else(|| format!("a {:?}", r.kind)),
        other => format!("{other:?}"),
    };
    let rows = sk.constraints.iter().filter(|c| c.origin == Origin::Stated)
        .map(|c| {
            let args: Vec<String> = c.args.iter().map(said).collect();
            format!("{} {} {}", c.kind.name(), args.join(", "), c.claim)
        })
        .collect();
    (holds(e), rows)
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: the documents of `HEAVY`")]
fn a_heavy_solve_written_back_is_the_drawing_solved() {
    held(true, written_back);
}

#[test]
fn a_solve_written_back_is_the_drawing_solved() {
    held(false, written_back);
}

/// **A hint is inert** (P3): with every seed the document writes put elsewhere it states the
/// same things of the same things, so all a hint changes is which of their solutions is drawn.
fn hints_inert(_: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    fn stir(body: &mut [Stmt], rng: &mut Rng) {
        let mut off = |v: &mut f64| *v += (1.0 + v.abs()) * rng.uniform(-0.2, 0.2);
        let mut blocks = Vec::new();
        for st in body {
            match &mut st.kind {
                StmtKind::Decl(d) => {
                    d.seed.iter_mut().for_each(&mut off);
                    for kid in d.children.iter_mut().flatten() {
                        if let syntax::Kid::Hint(s) = kid {
                            s.v.iter_mut().for_each(&mut off);
                        }
                    }
                }
                StmtKind::Block(b) => blocks.push(b),
                _ => {}
            }
        }
        for b in blocks {
            stir(&mut b.body, rng);
        }
    }
    let mut other = prog.clone();
    let mut rng = Rng::new(7);
    for c in &mut other.components {
        stir(&mut c.body, &mut rng);
    }
    let e2 = elaborate(&other);
    if let Some(d) = e2.errors().next() {
        // (a start whose solid cannot be meshed and loaded is refused, as `scenarios` says)
        if over_a_mesh(e) && d.message.contains("cannot drive the drawing") {
            return None;
        }
        return Some(format!("is refused by its hints: {}", d.message));
    }
    // (a hint chooses the solution drawn, and which faces of a body meet is the solution's)
    let (a, b) = ((named(e), stated(e).1), (named(&e2), stated(&e2).1));
    let other = a.1.iter().zip(&b.1).find(|(x, y)| x != y);
    (a != b).then(|| format!("states otherwise by its hints: {other:?}"))
}

#[test]
fn a_hint_states_nothing() {
    held(false, hints_inert);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a minute: the documents of `HEAVY`")]
fn a_hint_states_nothing_in_a_heavy_document() {
    held(true, hints_inert);
}

/// Each document reads as it does with its statements the other way up, whatever its reading goes
/// through: what was refused, or read as something else, where a statement stood above what it
/// reads.
#[test]
fn a_statement_may_stand_above_what_it_reads() {
    let pin = "in std.front {\n  o := point\n  fix((0mm, 0mm)) o\n}\n";
    let documents = [
        // a set, used above where it is defined
        "unit mm\nuse std\nuse std.solids\no := point\nfix((0, 0, 0)) o\n\
         ball := { q | q distance(<= 2mm) o }\ns := solid(ball)\n".to_string(),
        // a traced component, its body's points below the line over them
        format!("unit mm\nuse std\n{pin}component Pin(o: point, th: Angle) {{\n  \
                 p := point hint((30, 0))\n  s := line(p, o)\n  \
                 o distance(30mm * cos(th), along: u) p\n  \
                 o distance(30mm * sin(th), along: v) p\n}}\n\
                 k := trace(Pin(o, th: 0deg).p over th in (0deg, 90deg))\n"),
        // and one with a rate and where it starts
        format!("unit mm\nuse std\n{pin}component Drag(o: point, a: Length, u: Scalar) {{\n  \
                 p := point hint((0, 30))\n  q := point\n  string := line(p, q)\n  \
                 length(a) string\n  q level(v) o\n  o distance(a * u, along: u) q\n  \
                 rate(p over u) parallel string\n  initially {{ p level(u) o }}\n}}\n\
                 both_ways := trace(Drag(o, a: 30mm, u: 0).p over u in (-3, 3))\n"),
        // a line over the end another line mints, over a third's
        "use std\nin std.front {\nl := line(hint((0, 0)), hint((3, 0)))\n\
         n := line(l.p2, hint((8, 4)))\nm := line(n.p2, l.p2)\n}\n".to_string(),
        // a plane square to another's own axes
        "use std\np := plane\nq := plane(u: p.normal, v: p.u)\n".to_string(),
        // a seed read off a seed read off a seed
        "use std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10mm, 2))\n\
         c := point hint(at: b)\nd := line(hint((c.x, c.y + 4mm)), hint((c.x, 1)))\n}\n".to_string(),
        // an axis called by a direction word, given to a word that takes either
        "use std\nuse std.place (seats)\ncomponent B() {\n  p := point\n  \
         p coincident std.origin\n}\ne := point\nfix((1, 2, 3)) e\ndown := axis\n\
         down parallel(sense: opposite) std.z\nstd.origin coincident down\ng := B()\n\
         g seats(turn: 180deg, up: down, east: std.x) e\n".to_string(),
        // a face family written as a set, over the paths it runs along, its body turned over too
        "unit mm\nuse std\nuse std.stations\ncomponent Ring(g: path, rail: path, s: Scalar) {\n  \
         st := std.stations.On(g, up: std.y, s: s)\n  rim := point in st.n, std.front\n  \
         rim coincident rail\n  in st.n {\n    k := circle(center: st.n.origin)\n    \
         rim coincident k\n  }\n  f := face(k)\n}\nin std.front {\n  base := point\n  \
         top := point\n  fix((0mm, 0mm)) base\n  fix((0mm, 90mm)) top\n  \
         mid := line(base, top)\n  r0 := point\n  r1 := point\n  fix((30mm, 0mm)) r0\n  \
         fix((20mm, 90mm)) r1\n  rims := line(r0, r1)\n}\nparam s: Scalar over (0, 1)\n\
         ring := { p | some s: p in Ring(mid, rims).f at s }\nbody := solid(ring)\n".to_string(),
    ];
    for text in documents {
        let prog = linked(&text, &text, &examples());
        let e = elaborate(&prog);
        assert!(e.errors().next().is_none(), "{text}{}", e.errors().next().unwrap().message);
        let mut up = prog.clone();
        for c in &mut up.components {
            turn_over(&mut c.body);
        }
        if let Some(why) = differ("", &e, &elaborate(&up)) {
            panic!("{text}the other way up, it {why}");
        }
    }
}

fn turn_over(body: &mut [Stmt]) {
    body.reverse();
    for st in body {
        match &mut st.kind {
            StmtKind::Block(b) => turn_over(&mut b.body),
            StmtKind::Set(set) => turn_over(&mut set.lit.body),
            _ => {}
        }
    }
}

/// `text` solved, and its seeds written back.
fn committed(text: &str) -> String {
    let prog = linked(text, text, &examples());
    let e = elaborate(&prog);
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success);
    edit::commit_seeds(&e, &sk, &prog).text
}

/// The names a line was written over stay its own where its corner is rounded: they say where the
/// corner is, and a pose written over them would drop it.
#[test]
fn a_line_keeps_the_corners_it_was_written_over() {
    let out = committed("unit mm\nuse std\nin std.top {\np := point\nq := point\ns := point\n\
        fix((0, 0)) p\nfix((60, 0)) q\nfix((60, 40)) s\n\
        (a := line(p, q)) -> round(r: 5mm) (b := line(q, s)) -> round(r: 5mm) \
        (c := line(s, p)) -> round(r: 5mm) close\n}\n");
    for line in ["line(p, q)", "line(q, s)", "line(s, p)"] {
        assert!(out.contains(line), "expected `{line}`:\n{out}");
    }
}

/// A point nothing seeds that is solved to the origin is recorded there: left bare it would
/// start where it was scattered, and not where it was solved.
#[test]
fn a_point_solved_to_the_origin_is_written_back() {
    let out = committed("use std\nin std.front {\nb := point\nb coincident std.front.origin\n}\n");
    assert!(out.contains("b := point hint((0, 0))"), "{out}");
}
/// **A station in Frenet's frame faces the way its curve runs, whatever the order** (P2): it was
/// started from a point nothing seeds, so three orders in sixty turned the plane over.
#[test]
fn a_station_faces_the_way_its_curve_runs_in_any_order() {
    let name = "paths/frenet.sv";
    let path = examples().join(name);
    let prog = linked(&std::fs::read_to_string(&path).unwrap(), name, path.parent().unwrap());
    let orders: Vec<u32> = (0..60).collect();
    let turned: Vec<u32> = par::map(&orders, |&seed| {
        let e = elaborate(&shuffled(&prog, seed));
        let mut sk = e.sketch.clone();
        assert!(solve::solve(&mut sk, Default::default()).success, "order {seed}");
        // the binormal of a helix that climbs leans up the axis
        (numbers(&e, &sk)["here.n.v"][2] < 0.0).then_some(seed)
    }).into_iter().flatten().collect();
    assert!(turned.is_empty(), "turned over in orders {turned:?}");
}

/// **Planes with nothing in common are placed apart** (#61): one whose statements disagree at the
/// seeds — its origin on two points drawn apart until the solve brings them together — leaves
/// another exactly where it stands without it, wherever either is written.  Searched for together,
/// the other came to its second answer, turned over.
#[test]
fn a_plane_its_seeds_contradict_moves_no_other() {
    let head = "unit mm\nuse std\nuse std.place (aligned)\nin std.front {\n  \
                a := point hint((10, 0))\n  b := point hint((40, 25))\n}\n\
                at := point\nfix((7, 8, 9)) at\n";
    let apart = "p := plane\np aligned std.top\np.origin coincident a\np.origin coincident b\n";
    let alone = "q := plane\nq.u angle(40deg, about: q.v) std.y\n\
                 std.x angle(100deg, about: std.z) q.u\nq.v perpendicular q.u\n\
                 q.v perpendicular std.x\nq.origin coincident at\n";
    let stands = |text: &str| {
        let e = elaborate(&linked(text, text, &examples()));
        assert!(e.errors().next().is_none(), "{text}{}", e.errors().next().unwrap().message);
        let q = e.map.ent_named("q").unwrap();
        let chart = e.sketch.frames[q.i()].chart.as_ref().unwrap();
        let d = e.sketch.axes[chart.u as usize].d;
        d.into_iter().chain(chart.o).map(|p| e.sketch.params[p as usize].value).collect::<Vec<_>>()
    };
    let on_its_own = stands(&format!("{head}{alone}"));
    for text in [format!("{head}{apart}{alone}"), format!("{head}{alone}{apart}")] {
        let got = stands(&text);
        for (x, y) in got.iter().zip(&on_its_own) {
            assert!((x - y).abs() < 1e-9, "{text}{got:?} and not {on_its_own:?}");
        }
    }
}

/// Where plane `name` of `text` starts, and where it solves to: its `u`, its `v` and its origin.
fn starts_and_solves(text: &str, name: &str) -> [Vec<f64>; 2] {
    let e = elaborate(&linked(text, text, &examples()));
    assert!(e.errors().next().is_none(), "{text}{}", e.errors().next().unwrap().message);
    let chart = e.sketch.frames[e.map.ent_named(name).unwrap().i()].chart.clone().unwrap();
    let at = |sk: &Sketch| {
        [chart.u, chart.v].into_iter().flat_map(|k| sk.axes[k as usize].d).chain(chart.o)
            .map(|p| sk.params[p as usize].value).collect::<Vec<_>>()
    };
    let mut sk = e.sketch.clone();
    assert!(solve::solve(&mut sk, Default::default()).success, "{text}");
    [at(&e.sketch), at(&sk)]
}

fn near(got: &[f64], want: &[f64], text: &str) {
    let close = got.iter().zip(want).all(|(x, y)| (x - y).abs() < 1e-6);
    assert!(close, "{text}{got:?} and not {want:?}");
}

/// **An axis stated to run as another does starts that way** (#61), however many axes are made
/// before it: seeded by its place among them, it started either way round.
#[test]
fn an_axis_starts_the_way_it_is_stated_to_run() {
    for before in 0..8 {
        let more: String = (0..before).map(|k| format!("x{k} := axis\n")).collect();
        for (one, two) in [("l", "m"), ("m", "l")] {
            // `m` runs as `l` does, which runs as the rake does: read outward from the rake
            let text = format!("unit mm\nuse std\nrake := axis\nfix(dir == (0, 0.6, 0.8)) rake\n\
                                {more}{one} := axis\n{two} := axis\nm parallel l\n\
                                l parallel rake\n");
            let e = elaborate(&linked(&text, &text, &examples()));
            assert!(e.errors().next().is_none(), "{text}{}", e.errors().next().unwrap().message);
            for name in ["l", "m"] {
                let d = e.sketch.axes[e.map.ent_named(name).unwrap().i()].d;
                near(&d.map(|q| e.sketch.params[q as usize].value), &[0.0, 0.6, 0.8], &text);
            }
        }
    }
}

/// **A plane placed by its normal starts turned as it is stated to be** (#61): its axes are solved
/// with it, by the rows that hold it square to them.
#[test]
fn a_plane_whose_normal_is_stated_starts_square_to_it() {
    let head = "unit mm\nuse std\nrake := axis hint(dir: (0, 1, 1))\nfix(dir == (0, 1, 1)) rake\n";
    let plane = "p := plane\np.normal parallel(sense: same) rake\np.u parallel(sense: same) std.x\n\
                 p.origin coincident std.origin\n";
    let text = format!("{head}{plane}");
    let [start, _] = starts_and_solves(&text, "p");
    let h = 0.5f64.sqrt();
    near(&start, &[1.0, 0.0, 0.0, 0.0, h, -h, 0.0, 0.0, 0.0], &text);
}

/// **A plane placed on an axis is placed by what says where the axis runs** (#61), though the
/// axis's direction is placed before it: on an axis free to slide, it started wherever the search
/// had left it.
#[test]
fn a_plane_on_an_axis_starts_on_the_axis_as_stated() {
    let text = "unit mm\nuse std\nuse std.place (aligned, raised)\n\
                in std.front { a := point hint((-8, 35)) }\nfix((-8, 35)) a\n\
                q := plane(v: hint(dir: (0, 1, 0)))\nq.v parallel(sense: same) std.y\n\
                std.x angle(-5deg, about: std.y) q.u\nq.u perpendicular q.v\n\
                q.origin coincident a\n\
                p := plane(v: hint(dir: (0, 1, 0))) hint(origin: (0, 0, 39))\np aligned q\n\
                p.origin raised(d: 4mm, along: q.normal) a\n";
    let [start, solved] = starts_and_solves(text, "p");
    near(&start, &solved, text);
}

/// **A body over a solid written under it is that solid's** (#61), whatever stands between them:
/// one refused there moved every later one up, and the body read another's place, or none.
#[test]
fn a_refused_solid_leaves_a_body_above_it_its_stock() {
    let head = "unit mm\nuse std\nuse std.solids\nin std.front {\n  \
                c := circle(center: std.origin) hint(r: 3)\n  radius(3) c\n  \
                a := line(std.origin, hint((5, 5)))\n  b := line(std.origin, hint((9, 5)))\n}\n";
    let prism = |name: &str, face: &str| {
        format!("{name} := solid(std.solids.Prism(face({face}), from: -5mm, to: 5mm))\n")
    };
    for under in ["", "last"] {
        let last = if under.is_empty() { String::new() } else { prism(under, "c") };
        let text = format!("{head}kept := solid(peg)\nother := solid(kept)\n{}{}{last}",
                           prism("bad", "a, b"), prism("peg", "c"));
        let e = elaborate(&linked(&text, &text, &examples()));
        assert!(e.errors().next().is_some(), "the open face is refused");
        let solid = |name: &str| e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`: {text}")).i();
        let stock = |i: usize| match e.sketch.solids[i].def {
            SolidDef::Body { stock, .. } => stock as usize,
            _ => panic!("`kept` is a body"),
        };
        assert_eq!(stock(solid("kept")), solid("peg"), "{text}");
        assert_eq!(stock(solid("other")), solid("kept"), "{text}");
    }
}
