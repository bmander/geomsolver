//! What the curve tests share: a document built or the test fails saying why, the involute's
//! closed form, and the finite-difference check of a compiled system's Jacobian — what the
//! spatial tests share: a document read or refused, and the arithmetic of lines in space — and
//! what the block-solve tests and their measurements share: a solve under one `BlockMode`, a pose
//! to the bit, the corpus they are measured over, the rough starts made from a solution, and how
//! far one pose is from another.
//!
//! Beside them, by what they read a document as: `text` (`read` and solved), `parsed`
//! (`common::parse`, a link diagnostic left to the elaboration), `linked` (a host's parse, the
//! elaboration unchecked), `lenient` (every diagnostic returned rather than asserted) and
//! `gestures` (the edit tests' harness); `rounds`, the closed forms rounds are held to;
//! `bench`, brep-bench's swept cases the swept tests read; and `step`, a STEP file written by hand.
#![allow(dead_code)]

pub mod gestures;
pub mod lenient;
pub mod linked;
pub mod parsed;
pub mod rounds;
pub mod text;

use gcs_core::brep::{export, sweep::Say};
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::io;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::rng::Rng;
use gcs_core::solve::{BlockMode, SolveOpts};
use gcs_core::space::{cross, norm, sub};
use gcs_core::system::System;

pub fn build(src: &str) -> Elaborated {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "{:?}", errs.iter().map(|e| &e.message).collect::<Vec<_>>());
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>());
    e
}

/// Where the involute of the circle at `(cx, cy)` of base radius `rb` is at roll `u_deg`,
/// worked out here rather than asked of the core — so a test and the thing it tests do not
/// share an implementation.
pub fn involute_at(cx: f64, cy: f64, rb: f64, u_deg: f64) -> (f64, f64) {
    let r = u_deg.to_radians();
    (cx + rb * (r.cos() + r * r.sin()), cy + rb * (r.sin() - r * r.cos()))
}

/// The radius of curvature of the plane curve `c` at `t`, by central differences of its points
/// with step `h`: `|C'|³ / |C' × C''|` — a reference worked out here, never asked of the core.
pub fn radius_by_differences(c: impl Fn(f64) -> (f64, f64), t: f64, h: f64) -> f64 {
    let (p, q, r) = (c(t - h), c(t), c(t + h));
    let (dx, dy) = ((r.0 - p.0) / (2.0 * h), (r.1 - p.1) / (2.0 * h));
    let (ddx, ddy) = ((r.0 - 2.0 * q.0 + p.0) / (h * h), (r.1 - 2.0 * q.1 + p.1) / (h * h));
    (dx * dx + dy * dy).powf(1.5) / (dx * ddy - dy * ddx).abs()
}

/// **The Jacobian the kernels write is the system's own derivative**: every column of the
/// assembled Jacobian against a central difference of the assembled residuals, so a tape's
/// gradient, a kernel's column order and `params_on`'s are all checked at once.
pub fn fd_jacobian(sk: &Sketch, tol: f64) {
    let mut sys = System::new(sk);
    let z = sys.z0(sk);
    let dense = sys.jacobian_dense(&z);
    for j in 0..z.len() {
        let h = 1e-6 * z[j].abs().max(1.0);
        let (mut lo, mut hi) = (z.clone(), z.clone());
        lo[j] -= h;
        hi[j] += h;
        let (a, b) = (sys.residuals(&lo), sys.residuals(&hi));
        for i in 0..sys.n_res {
            let fd = (b[i] - a[i]) / (2.0 * h);
            let got = dense.at(i, j);
            assert!(
                (got - fd).abs() <= tol * fd.abs().max(1.0),
                "d r{i} / d z{j}: kernel {got}, finite difference {fd}",
            );
        }
    }
}

/* -- the spatial tests' --------------------------------------------------------------------- */

/// `src` parsed and elaborated with no error, or the test fails with every diagnostic.
pub fn read(src: &str) -> Elaborated {
    read_but(src, |_| false)
}

/// `read`, past the promise every definition is held to (`promise`): for a test of another rule
/// whose bodies only relate what they are given, or leave a point free, on purpose.
pub fn read_past_promise(src: &str) -> Elaborated {
    read_but(src, promise)
}

/// `src` parsed and elaborated with no error but those `pass` lets through.
fn read_but(src: &str, pass: fn(&gcs_core::program::Diag) -> bool) -> Elaborated {
    let (prog, errs, linked) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty() && linked.is_empty(), "does not parse: {errs:?} {linked:?}\n{src}");
    let e = elaborate(&prog);
    let said: Vec<String> = e.errors().filter(|d| !pass(d))
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    assert!(said.is_empty(), "does not elaborate: {said:?}\n{src}");
    e
}

/// The bearing an involute flank starts from, in degrees: the `phase` its instance was given — a
/// `ring`'s turned copy's being its representative's, turned `k` steps of `360/n`.
pub fn curve_phase(sk: &Sketch, ci: usize) -> f64 {
    match sk.turn_of(EntRef::new(gcs_core::model::EntKind::Curve, ci)) {
        Some(t) => sk.curves[t.rep.i()].values[0] + 360.0 * t.k as f64 / t.n as f64,
        None => sk.curves[ci].values[0],
    }
}

/// An entity by the path the document reads it by — `tip[2]`, `g.t[3].l.lo`.
pub fn at_path(e: &Elaborated, n: &str) -> EntRef {
    e.map.entity_path(&e.sketch, n).unwrap_or_else(|| panic!("no `{n}`"))
}

/// `src` is refused with `code` and a message holding `needle`, shown at `at`.
pub fn refused(src: &str, code: &str, needle: &str, at: &str) {
    let (prog, errs, linked) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}");
    let e = elaborate(&prog);
    let saw: Vec<String> =
        e.diags.iter().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect();
    let d = e.diags.iter().find(|d| d.code.as_str() == code && d.message.contains(needle))
        .unwrap_or_else(|| panic!("expected {code} `{needle}`\n{src}\n{saw:#?}"));
    assert_eq!(d.span.slice(prog.text()), at, "{saw:?}");
}

/// Whether `d` is the promise every definition is held to (#562, E108 and E109).  A test of
/// another rule — how a call binds, how an edit splices — writes the smallest body that shows it,
/// often one that only relates its operands or leaves a point free, and reads the document past
/// these alone.
pub fn promise(d: &gcs_core::program::Diag) -> bool {
    matches!(d.code, gcs_core::program::Code::E108 | gcs_core::program::Code::E109)
}

/// `e`'s errors but the promise's (`promise`).
pub fn other_errors(e: &Elaborated) -> Vec<&gcs_core::program::Diag> {
    e.errors().filter(|d| !promise(d)).collect()
}

/// The entity the document calls `n`.
pub fn ent(e: &Elaborated, n: &str) -> EntRef {
    e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`"))
}

/// The kinds of the constraints the document states, in order.
pub fn kinds(e: &Elaborated) -> Vec<gcs_core::constraints::CKind> {
    e.sketch.user_constraints().iter().map(|c| c.kind).collect()
}

/// The plane the point the document calls `n` is drawn in.
pub fn plane_of(e: &Elaborated, n: &str) -> Option<usize> {
    e.sketch.plane_of(ent(e, n).i())
}

/// The elaborated drawing solved, or the test fails saying why.
pub fn solved(e: &Elaborated) -> Sketch {
    let mut sk = e.sketch.clone();
    let r = gcs_core::solve::solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    sk
}

/// `src` read (`read`) and solved: the elaboration, and its sketch solved.
pub fn read_solved(src: &str) -> (Elaborated, Sketch) {
    let e = read(src);
    let sk = solved(&e);
    (e, sk)
}

/// The solid the document calls `n`, by index.
pub fn solid_named(e: &Elaborated, n: &str) -> usize {
    at_path(e, n).i()
}

/// What `f` returns, and the lines it said through the `Say` it is handed.
pub fn saying<T>(f: impl FnOnce(&Say) -> T) -> (T, String) {
    let lines = std::sync::Mutex::new(Vec::<String>::new());
    let say = Say { stage: &|l: &str| lines.lock().unwrap().push(l.to_string()), mark: &|_| {} };
    let out = f(&say);
    (out, lines.into_inner().unwrap().join("\n"))
}

/// The solid `e` calls `name` built exactly by this kernel at the export's own tolerance, and what
/// the build said (`saying`); a refusal panics with it.
pub fn built(e: &Elaborated, name: &str) -> (export::Exact, String) {
    let body = fixtures::solid(e, name);
    let (exact, said) = saying(|say| export::exact(&e.sketch, body, None, None, say));
    (exact.unwrap_or_else(|r| panic!("{r:?}\n{said}")), said)
}

/// The solids built and evaluated while `work` runs, by index, in the order begun.
#[derive(Default)]
struct Builds(std::cell::RefCell<Vec<(gcs_core::progress::Kind, usize)>>);

impl gcs_core::progress::Listener for Builds {
    fn begin(&self, work: &gcs_core::progress::Work) {
        use gcs_core::progress::{At, Kind};
        if let (Kind::Build | Kind::Evaluate, Some(At::Solid(i))) = (work.kind, work.at) {
            self.0.borrow_mut().push((work.kind, i));
        }
    }
    fn end(&self, _: &gcs_core::progress::Work, _: f64, _: f64) {}
}

/// What `work` returns, and the solids built and evaluated while it ran (`Builds`).
pub fn counted<T>(work: impl FnOnce() -> T) -> (T, Vec<(gcs_core::progress::Kind, usize)>) {
    let heard = std::rc::Rc::new(Builds::default());
    let out = gcs_core::progress::listen(heard.clone(), work);
    let builds = heard.0.borrow().clone();
    (out, builds)
}

/// The freedom a sketch has left.
/// What `sk`'s freedoms are, as the structure of its rows says: its unknowns less the rank its
/// rows take of them, and that rank.
pub fn freedoms(sk: &Sketch) -> (i64, usize) {
    let opts = DiagnoseOptions { numeric: Some(false), conflicts: Some(false),
                                 solid_claims: false, ..DiagnoseOptions::default() };
    let d = diagnose(&mut sk.clone(), opts);
    (d.dof, d.structural_rank)
}

pub fn dof(sk: &mut Sketch) -> i64 {
    diagnose(sk, DiagnoseOptions::default()).dof
}

/// Where the point the document calls `n` stands in space.
pub fn at(e: &Elaborated, n: &str) -> [f64; 3] {
    e.sketch.world_point(ent(e, n).i())
}

/// Each statement as `describe` reads it back, in the document's names.
pub fn said(e: &Elaborated) -> Vec<String> {
    e.sketch
        .user_constraints()
        .iter()
        .map(|c| io::describe_with(c, &|r| e.map.name_of(r).cloned()))
        .collect()
}

/// `got` within 1e-9 of `want`, relative: a volume against its closed form.
pub fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
}

/// Two numbers alike to 1e-8.
pub fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-8
}

/// A line's two ends where they stand in space.
pub fn ends(sk: &Sketch, l: EntRef) -> ([f64; 3], [f64; 3]) {
    let l = &sk.lines[l.i()];
    (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize))
}

/// An axis's direction as it stands.
pub fn dir(sk: &Sketch, axis: usize) -> [f64; 3] {
    sk.axes[axis].d.map(|p| sk.params[p as usize].value)
}

/// The axis's direction set to `d`, as a seed.
pub fn set_dir(sk: &mut Sketch, axis: usize, d: [f64; 3]) {
    for (k, q) in sk.axes[axis].d.into_iter().enumerate() {
        sk.params[q as usize].value = d[k];
    }
}

/// The unit vector along `a`.
pub fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = norm(a);
    [a[0] / l, a[1] / l, a[2] / l]
}

/// `p`'s distance from the line through `a` along `d`.
pub fn off_line(p: [f64; 3], a: [f64; 3], d: [f64; 3]) -> f64 {
    norm(cross(sub(p, a), d)) / norm(d)
}

/* -- the block-solve tests' ----------------------------------------------------------------- */

/// The default solve, as solventc runs it, with the block pass under `blocks`.
pub fn with_blocks(blocks: BlockMode) -> SolveOpts {
    SolveOpts { blocks, ..SolveOpts::default() }
}

/// Every parameter's value, bit for bit: what "the same pose" means when a path must not move it.
pub fn bits(sk: &Sketch) -> Vec<u64> {
    sk.get_x().into_iter().map(f64::to_bits).collect()
}

/// How far `sk`'s parameters are from `reference`'s, the worst of them over the reference's
/// extent.
pub fn apart(sk: &Sketch, reference: &Sketch) -> f64 {
    sk.get_x().iter().zip(reference.get_x()).map(|(x, y)| (x - y).abs()).fold(0., f64::max)
        / reference.extent()
}

/// How far `sk`'s points (in space, so that a view turned over with its drawing is the same
/// pose) and radii are from `reference`'s, over the reference's extent.
pub fn off(sk: &Sketch, reference: &Sketch) -> f64 {
    let e = reference.extent();
    let points = (0..reference.points.len()).map(|i| {
        let (a, b) = (sk.world_point(i), reference.world_point(i));
        (0..3).map(|k| (a[k] - b[k]).abs()).fold(0., f64::max)
    });
    let radii = reference.circles.iter().map(|c| c.radius)
        .chain(reference.arcs.iter().map(|a| a.radius))
        .map(|i| (sk.params[i as usize].value - reference.params[i as usize].value).abs());
    points.chain(radii).fold(0., f64::max) / e
}

/// A document the measurements read, by the name they print it under.
pub struct Doc {
    pub name: String,
    pub sketch: Sketch,
}

/// Every example document that elaborates, as solventc reads it (`fixtures::examples`), and the
/// spiral-bevel designs.
pub fn corpus() -> Vec<Doc> {
    let mut docs = Vec::new();
    for (name, e) in fixtures::examples() {
        match e {
            Some(e) if e.ok() => docs.push(Doc { name, sketch: e.sketch }),
            _ => println!("skip {name}: does not elaborate"),
        }
    }
    for (label, text) in fixtures::gear::designs() {
        let sketch = fixtures::gear::unsolved(&text).sketch;
        docs.push(Doc { name: format!("spiral_bevel@{label}"), sketch });
    }
    docs
}

/// The kinds of rough start `rough_starts` makes, by the index it tags each with.
pub const ROUGH: [&str; 3] = ["halved", "doubled", "jittered"];

/// The rough starts the measurements solve from, made from a solution: halved and doubled about
/// its centroid (`scaled`), and jittered by up to a thousandth of the extent with three seeds
/// (`jittered`) — each tagged with its kind's index in `ROUGH` and labelled.
pub fn rough_starts(solution: &Sketch) -> Vec<(usize, String, Sketch)> {
    let mut starts =
        vec![(0, "x0.5".into(), scaled(solution, 0.5)), (1, "x2".into(), scaled(solution, 2.))];
    for seed in 1..=3 {
        starts.push((2, format!("jitter{seed}"), jittered(solution, 0.001, seed)));
    }
    starts
}

/// Scale every free point coordinate about the free points' centroid by `f`, and every free
/// radius by `f`.
pub fn scaled(sk: &Sketch, f: f64) -> Sketch {
    let mut out = sk.clone();
    let free: Vec<(u32, u32)> = sk.points.iter().map(|p| (p.x, p.y))
        .filter(|&(x, y)| !sk.params[x as usize].fixed || !sk.params[y as usize].fixed).collect();
    if free.is_empty() { return out; }
    let n = free.len() as f64;
    let cx = free.iter().map(|&(x, _)| sk.params[x as usize].value).sum::<f64>() / n;
    let cy = free.iter().map(|&(_, y)| sk.params[y as usize].value).sum::<f64>() / n;
    for &(x, y) in &free {
        for (i, c) in [(x, cx), (y, cy)] {
            let p = &mut out.params[i as usize];
            if !p.fixed { p.value = c + f * (p.value - c); }
        }
    }
    for r in sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius)) {
        let p = &mut out.params[r as usize];
        if !p.fixed { p.value *= f; }
    }
    out
}

/// Jitter every free point coordinate by up to `amount` of the extent, and every free radius by
/// up to `amount` of itself.
pub fn jittered(sk: &Sketch, amount: f64, seed: u32) -> Sketch {
    let mut out = sk.clone();
    let mut rng = Rng::new(seed);
    let e = sk.extent();
    for p in &sk.points {
        for i in [p.x, p.y] {
            let q = &mut out.params[i as usize];
            if !q.fixed { q.value += rng.uniform(-amount, amount) * e; }
        }
    }
    for r in sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius)) {
        let q = &mut out.params[r as usize];
        if !q.fixed { q.value *= 1. + rng.uniform(-amount, amount); }
    }
    out
}

/// How many blocks `sk`'s equations have in their block-triangular order.
pub fn blocks_of(sk: &Sketch) -> usize {
    System::new(sk).block_order().blocks.len()
}

/// Whether `sk` has no freedom left: no column its block order leaves under-determined.
pub fn is_determined(sk: &Sketch) -> bool {
    System::new(sk).block_order().under_cols.is_empty()
}

/// Stand plane `pi` where `b` says: its axes turned to `b`'s directions and its place moved —
/// for a test that holds a sketch and turns a plane by hand, as a solve would.
pub fn set_basis(sk: &mut Sketch, pi: usize, b: gcs_core::plane::Basis) {
    let (u, v) = (sk.frames[pi].u as usize, sk.frames[pi].v as usize);
    for (r, d) in [(u, b.u), (v, b.v)] {
        for k in 0..3 {
            let q = sk.axes[r].d[k] as usize;
            sk.params[q].value = d[k];
        }
    }
    sk.set_plane_origin(pi, b.o);
}

/// Move the whole of space rigidly: every axis turned by `turn`, and every plane's place and
/// every point in space turned and then shifted by `shift` — what a part looks like picked up
/// and set down elsewhere.
pub fn move_space(sk: &mut Sketch, turn: impl Fn([f64; 3]) -> [f64; 3], shift: [f64; 3]) {
    let moved = |x: [f64; 3]| {
        let t = turn(x);
        [t[0] + shift[0], t[1] + shift[1], t[2] + shift[2]]
    };
    for r in 0..sk.axes.len() {
        let d = sk.axes[r].d.map(|k| sk.params[k as usize].value);
        for (k, x) in turn(d).into_iter().enumerate() {
            let q = sk.axes[r].d[k] as usize;
            sk.params[q].value = x;
        }
    }
    for p in 0..sk.frames.len() {
        let o = sk.basis(p).o;
        sk.set_plane_origin(p, moved(o));
    }
    for i in 0..sk.points.len() {
        let Some(z) = sk.points[i].z else { continue };
        let ps = [sk.points[i].x, sk.points[i].y, z];
        let at = moved(ps.map(|k| sk.params[k as usize].value));
        for k in 0..3 {
            sk.params[ps[k] as usize].value = at[k];
        }
    }
}

/// `syntax::parse`, linked against the library — what a host does, so `use std` reads.
pub fn parse(src: &str) -> (gcs_core::syntax::Program, Vec<gcs_core::syntax::SynErr>) {
    let (p, errs, _) = gcs_core::library::parse_linked(src);
    (p, errs)
}

/// `syntax::parse_legacy`, linked against the library.
pub fn parse_legacy(src: &str) -> (gcs_core::syntax::Program, Vec<gcs_core::syntax::SynErr>) {
    let (mut p, errs) = gcs_core::syntax::parse_legacy(src);
    let _ = gcs_core::modules::link(&mut p, &mut gcs_core::library::resolve);
    (p, errs)
}

/// The points `use std` adds to a document: the four standard planes' origins and `std.origin`,
/// numbered after the document's own.
pub const STD_POINTS: usize = 5;

/// A 2D document drawn in the front plane: `use std`, and every statement but a `unit`, a `use`,
/// a `style` and a component's definition inside one `in std.front { … }` — what a document
/// written before points stood in space says now (`docs/planes-plan.md`).  One that already says
/// `use std` is taken as written.
pub fn front(src: &str) -> String {
    let says_std = |l: &str| l.trim() == "use std" || l.trim().starts_with("use std (");
    if src.lines().any(says_std) {
        return src.to_string();   // written for the front already
    }
    let (mut head, mut body, mut defs) = (String::new(), String::new(), String::new());
    let mut depth = 0i32;
    for line in src.lines() {
        let t = line.trim_start();
        let opens = |s: &str| s.matches('{').count() as i32 - s.matches('}').count() as i32;
        if depth > 0 {
            defs.push_str(line);
            defs.push('\n');
            depth += opens(line);
        } else if t.starts_with("component ") {
            defs.push_str(line);
            defs.push('\n');
            depth = opens(line);
        } else if t.starts_with("unit ") || t.starts_with("use ") || t.starts_with("style ") {
            head.push_str(line);
            head.push('\n');
        } else {
            body.push_str(line);
            body.push('\n');
        }
    }
    // `std.place`'s two words between points, where the source writes them (§9.9)
    let infix = |w: &str| src.lines().any(|l| {
        let t: Vec<&str> = l.split_whitespace().collect();
        (1..t.len().saturating_sub(1)).any(|i| t[i] == w && !["->", ":=", "claim"].contains(&t[i - 1]))
    });
    let words: Vec<&str> = ["horizontal", "vertical"].into_iter().filter(|w| infix(w)).collect();
    let std = match (head.lines().any(says_std), words.is_empty()) {
        (true, _) => String::new(),
        (false, true) => "use std\n".to_string(),
        (false, false) => format!("use std\nuse std.place ({})\n", words.join(", ")),
    };
    format!("{head}{std}{defs}in std.front {{\n{body}}}\n")
}

/// A hand-built sketch drawn in one view: a held front plane, made here, with every point the
/// sketch has so far put in it — what a run, a rise or a level between two of them reads its
/// axes off (`docs/ordinate-plan.md`).  A 2D sketch with no plane has no axes to name.
pub struct View {
    pub plane: usize,
    pub u: EntRef,
    pub v: EntRef,
    pub origin: EntRef,
}

pub fn draw_in_front(sk: &mut Sketch) -> View {
    let n = sk.points.len();
    let plane = sk.fixed_plane(gcs_core::plane::Basis::page(), "front");
    for p in 0..n {
        sk.set_plane(p, Some(plane));
    }
    view_of(sk, plane)
}

/// The axes and origin of plane `plane`, as entities.
pub fn view_of(sk: &Sketch, plane: usize) -> View {
    let pl = &sk.frames[plane];
    let axis = |i: u32| EntRef::new(gcs_core::model::EntKind::Axis, i as usize);
    View { plane, u: axis(pl.u), v: axis(pl.v), origin: EntRef::point(pl.origin as usize) }
}

/// The upright block between the corners `lo` and `hi`, built by the kernel.
pub fn block(lo: [f64; 3], hi: [f64; 3]) -> gcs_core::brep::topo::Brep {
    use gcs_core::brep::build::{prism, Profile, ProfileEdge};
    let at = |x: f64, y: f64| [x, y, 0.0];
    let c = [at(lo[0], lo[1]), at(hi[0], lo[1]), at(hi[0], hi[1]), at(lo[0], hi[1])];
    let sides = (0..4).map(|i| ProfileEdge::Line { a: c[i], b: c[(i + 1) % 4] }).collect();
    let base = Profile { names: vec![], origin: [0.0; 3], normal: [0.0, 0.0, 1.0],
                         loops: vec![sides] };
    prism(&base, lo[2], hi[2]).unwrap()
}
