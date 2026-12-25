//! **A chain that enters an arc at its end** (#528): the arc's two written ends say where its
//! neighbours meet it, so every joint — the word standing at it, a corner nobody named, the seam
//! to a block's next copy — is read the way the chain walks the arc, and a closed chain through it
//! bounds a face.  Held against the same outline written with the arc turning clockwise from the
//! end the chain comes in by, and against the closed form of a slot.

use crate::common::at_path as ent;
use crate::common::parsed::read;
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts};
use std::f64::consts::PI;

/// A slot's right end: a line runs right to `b`, turns clockwise round `k` down to `d` and runs
/// back left to `f`.
fn slot(chain: &str, more: &str) -> String {
    format!("unit mm
use std
use std.solids
in std.front {{
  c := point
  fix((0, 0)) c
  a := point hint((-30, 12))
  b := point hint((2, 11))
  d := point hint((3, -9))
  f := point hint((-30, -12))
  fix((-30, 10)) a
  fix((-30, -10)) f
  {chain}
  radius(10) k
}}
{more}
")
}

fn solved(src: &str) -> Elaborated {
    let mut e = read(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}\n{src}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{src}\n{d:?}");
    e
}

/// The lines touch the arc where they join it: `l1` at (0, 10), `l2` at (0, −10).
fn touches(e: &Elaborated, src: &str) {
    for (name, y) in [("l1.p2", 10.0), ("l2.p1", -10.0)] {
        let p = e.sketch.world_point(ent(e, name).i());
        let q = e.sketch.world_point(ent(e, "c").i());
        let (dx, dz) = (p[0] - q[0], p[2] - q[2]);
        assert!(dx.abs() <= 1e-9 && (dz - y).abs() <= 1e-9, "{name} at {p:?}\n{src}");
    }
}

const K: &str = "(k := arc(center: c, start: d, end: b))";

/// **Each `-> tangent` holds where its joint is** (#528), whichever of the points the lines name:
/// both, or one, the other line's end threaded onto the end the chain meets.  Through 0.250 each
/// row was put at the arc's other end, and a line naming no end was threaded there too.
#[test]
fn a_tangency_is_stated_at_the_end_the_chain_meets() {
    for chain in [
        format!("(l1 := line(a, b)) -> tangent {K} -> tangent (l2 := line(d, f))"),
        format!("(l1 := line(a)) -> tangent {K} -> tangent (l2 := line(d, f))"),
        format!("(l1 := line(a, b)) -> tangent {K} -> tangent (l2 := line(p2: f))"),
        // named, and so walked by elaboration as well
        format!("way := (l1 := line(a, b)) -> tangent {K} -> tangent (l2 := line(d, f))"),
        // the same rows written out: an end's word is the end written
        format!("way := (l1 := line(a, b)) -> {K} -> (l2 := line(d, f))
  k tangent(at: end) l1
  k tangent(at: start) l2"),
        // the arc entered at its start, turning the other way
        "(l1 := line(a, b)) -> tangent (k := arc(center: c, start: b, end: d, sense: cw)) \
         -> tangent (l2 := line(d, f))".into(),
    ] {
        let src = slot(&chain, "");
        touches(&solved(&src), &src);
    }
}

/// Two arcs one after the other, each entered at its end: the first says where the second is met.
#[test]
fn an_arc_walked_back_says_where_the_next_is_entered() {
    let e = read(&slot("m := point hint((10, 0))
  (l1 := line(a, b)) -> tangent (k := arc(center: c, start: m, end: b)) ->
    (j := arc(center: c, start: d, end: m)) -> tangent (l2 := line(d, f))", ""));
    // which end of its arc each joint is at
    let at: Vec<[bool; 2]> = e.sketch.user_constraints().iter()
        .filter(|c| c.kind == CKind::RunsOn).map(|c| {
            let (a, p) = (&e.sketch.arcs[c.args[1].ent().i()], c.contact_point(&e.sketch).unwrap() as u32);
            [a.start == p, a.end == p]
        }).collect();
    assert_eq!(at, [[false, true], [true, false]]);
}

/// **An arc is walked one way** (#528): a chain that comes in by an arc's end goes out by its
/// start, so one written to go out where it came in names two points at the second joint, as a
/// line written so does.  And a round takes no arc walked from its end, wherever the chain says so.
#[test]
fn an_arc_is_left_at_its_other_end() {
    let said = |chain: &str| -> Vec<String> {
        crate::common::parse(&slot(chain, "")).1.into_iter().map(|e| e.message).collect()
    };
    let twice = said(&format!("(l1 := line(a, b)) -> {K} -> (l2 := line(b, f))"));
    assert_eq!(twice, ["the joint names two points: `k` leaves at `d` and `l2` arrives at `b`"]);
    let round = said(&format!("(l1 := line(a, b)) -> {K} -> round(r: 1mm) (l2 := line(p2: f))"));
    assert!(round.len() == 1 && round[0].contains("`k` is written to be walked from its end"),
            "{round:?}");
}

/// **A block's open joint meets its arc where the chain leaves it**: a scalloped ring, each arc
/// written from the point the next copy begins at, welded and tangent there.
#[test]
fn an_open_joint_leaves_an_arc_at_its_start() {
    let e = read(&crate::common::front("cycle 3 {
  p := point hint((0, 0))
  q := point hint((4, 0))
  r := point hint((6, 3))
  o := point hint((4, 3))
  (l := line(p, q)) -> tangent (k := arc(center: o, start: r, end: q)) -> tangent (m := line(r)) ->
}
cycle 3 {
  q2 := point hint((4, 0))
  r2 := point hint((6, 3))
  o2 := point hint((4, 3))
  (l2 := line(p2: q2)) -> tangent (k2 := arc(center: o2, start: r2, end: q2)) -> tangent
}
"));
    let sk = &e.sketch;
    // the first block's arcs, inside the copy; the second's, across the seam
    for i in 0..3 {
        let l2 = ent(&e, &format!("l2[{}]", (i + 1) % 3)).i();
        let k2 = ent(&e, &format!("k2[{i}]")).i();
        assert_eq!(sk.lines[l2].p1, sk.arcs[k2].start, "copy {i} is not welded on");
        let (m, k) = (ent(&e, &format!("m[{i}]")).i(), ent(&e, &format!("k[{i}]")).i());
        assert_eq!(sk.lines[m].p1, sk.arcs[k].start, "copy {i}");
    }
    let at = |c: &gcs_core::constraints::Constraint| {
        let (a, p) = (&sk.arcs[c.args[1].ent().i()], c.contact_point(sk).unwrap() as u32);
        (a.start == p) as usize
    };
    let starts: Vec<usize> = sk.user_constraints().iter()
        .filter(|c| c.kind == CKind::RunsOn).map(|c| at(c)).collect();
    assert_eq!((starts.iter().sum::<usize>(), starts.len()), (6, 12), "{starts:?}");
}

/// **A closed chain through an arc entered at its end is a face** (#528): the slot's end, a half
/// turn, is drawn as it is written — on the drawing's own points, no plane more — so the face
/// meets it, and its prism is the closed form's, `(30·20 + 50π)·5`.  Through 0.250 a named chain
/// drew the arc turned over on ends of its own, which met neither neighbour (E080), and refused a
/// half turn (E060).
#[test]
fn a_closed_chain_through_it_is_a_face() {
    let close = "-> (l3 := line(f, a)) -> close";
    let solid = "s := solid(std.solids.Prism(way, from: 0mm, to: 5mm))";
    let back = solved(&slot(&format!("way := (l1 := line(a, b)) -> tangent {K} -> tangent \
        (l2 := line(d, f)) {close}"), solid));
    let cw = solved(&slot(&format!("way := (l1 := line(a, b)) -> tangent \
        (k := arc(center: c, start: b, end: d, sense: cw)) -> tangent (l2 := line(d, f)) {close}"),
        solid));
    let volume = |e: &Elaborated| {
        let x = e.sketch.exact_solid(ent(e, "s").i()).expect("the slot");
        gcs_core::brep::props::volume(&x.brep)
    };
    let want = 5.0 * (600.0 + 50.0 * PI);
    for e in [&back, &cw] {
        assert!((volume(e) - want).abs() <= 1e-9 * want, "{} against {want}", volume(e));
    }
    assert_eq!(back.sketch.frames.len(), cw.sketch.frames.len());
    // and which way the chain runs it is kept by a copy and by the JSON
    let k = ent(&back, "k").i();
    assert!(back.sketch.arc_runs_back(k) && !back.sketch.drawn_from_end(k));
    let json = gcs_core::io::to_json(&back.sketch);
    let again = gcs_core::io::from_json(&json).expect("reads back");
    assert!(again.arc_runs_back(k));
}
