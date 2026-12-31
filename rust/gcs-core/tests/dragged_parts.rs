//! **What a drag's part of a drawing holds** (`graft::Part`): everything that moves with the point,
//! a curve worked out from other geometry with all it is worked out from — the panel a rail is laid
//! from, the mechanism a trace is taken of, the curve a bound is held along — each saying in the
//! part what it says in the drawing.  Each drawing here is one of the library's with a line of its
//! text taken out, as somebody editing it leaves it.

use std::collections::{BTreeMap, BTreeSet};

use gcs_core::constraints::{CKind, Constraint};
use gcs_core::decompose::PlanDrag;
use gcs_core::graft::{graft_onto, Part};
use gcs_core::model::{CurveBody, EntRef, Sketch};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::syntax::Program;
use gcs_core::system::System;
use gcs_core::{diagnose, least, modules, syntax};

use crate::guarantees::{held_of, sampled, HEAVY};

/// The example `name` without the line `gone`.
fn without(name: &str, gone: &str) -> Elaborated {
    saying(name, gone, "")
}

/// The example `name` with `instead` for its line `gone`.
fn saying(name: &str, gone: &str, instead: &str) -> Elaborated {
    let path = crate::guarantees::examples().join(name);
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.lines().any(|l| l.trim() == gone), "{name} has no line `{gone}`");
    let kept: String =
        text.lines().map(|l| if l.trim() == gone { instead } else { l }.to_string() + "\n").collect();
    elaborate(&crate::guarantees::linked(&kept, name, path.parent().unwrap()))
}

/// `without`, a drawing that is whole and solved.
fn loosened(name: &str, gone: &str) -> (Elaborated, Sketch) {
    solved(name, without(name, gone))
}

fn solved(name: &str, e: Elaborated) -> (Elaborated, Sketch) {
    assert_eq!(e.errors().count(), 0, "{name}: {:?}", e.errors().next());
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success, "{name}");
    (e, sk)
}

/// Point `at` pulled along x by a hundredth and then by a tenth of the drawing: after each frame
/// every row of the whole drawing holds, but a `least`'s, which are the part's.
fn drag(sk: &Sketch, at: EntRef, whole: &str) -> Sketch {
    let mut sk = sk.clone();
    let ((x, y), size) = (sk.point_xy(at.i()), sk.extent());
    let mut d = PlanDrag::new(&sk, at.i(), x, y, None, 0.05);
    for far in [0.01, 0.1] {
        let r = d.move_to(&mut sk, None, x + far * size, y);
        assert!(r.success, "{whole}: {}", r.message);
        let mut rows = sk.clone();
        rows.leasts.clear();
        let mut sys = System::new(&rows);
        let z = sys.z0(&rows);
        let off = sys.max_relative_residual(&z);
        assert!(off < 2e-6, "{whole}: a frame {far} along is off by {off:.1e}");
    }
    sk
}

/// A rail laid flat follows its panel (#645): the seam's end pulled round the lower rim takes the
/// flat sheet with it, and the lower rim let go of its radius does.
#[test]
fn a_laid_rail_follows_its_panel() {
    let name = "developable/offset_adapter.sv";
    for gone in ["xl angle(-40deg) seam_at", "radius(r1) lower"] {
        let (e, sk) = loosened(name, gone);
        let after = drag(&sk, e.map.ent_named("s").unwrap(), gone);
        let g = e.map.ent_named("flat.g").unwrap().i();
        let ((x, y), (u, v)) = (sk.point_xy(g), after.point_xy(g));
        assert!((u - x).hypot(v - y) > 1e-3, "{gone}: the flat sheet stands still");
    }
}

/// A sheet laid flat dragged about its own plane: its rails are read off a panel no point of it is
/// drawn on.
#[test]
fn a_flat_sheet_is_dragged_with_the_panel_it_is_laid_from() {
    let (e, sk) = loosened("developable/dory.sv", "fix((0mm, 1400mm)) b0");
    drag(&sk, e.map.ent_named("bottom_flat.f").unwrap(), "dory");
}

/// A curve the drawing traces of itself comes with the mechanism it was lowered from (#398 A): a
/// circle osculating it, let go of its radius, is dragged with that curve behind it.
#[test]
fn a_curve_traced_from_the_drawing_comes_with_what_it_is_traced_from() {
    let (e, sk) = loosened("generation/dwell.sv", "radius(25) osc");
    let part = Part::around(&sk, e.map.ent_named("k").unwrap());
    let lowered = |sk: &Sketch| sk.curve_defs.iter()
        .filter(|d| matches!(d.body, CurveBody::Followed(Some(_)))).count();
    assert_eq!((lowered(&sk), lowered(&part.sketch)), (1, 1));
    drag(&sk, e.map.ent_named("k").unwrap(), "dwell");
    let (e, sk) = loosened("generation/stride.sv", "path tangent ground hint(t: 25)");
    drag(&sk, e.map.ent_named("g0").unwrap(), "stride");
}

/// A row over an unknown is worked out in the part by what the unknown was declared as, and the
/// unknown stands there where the drawing has it: `v + 0mm` is a length and no constant.
#[test]
fn an_unknown_is_in_the_part_what_it_was_declared_as() {
    let (e, sk) = loosened("rates/chain.sv", "fix((0mm, 0mm)) a");
    let a = e.map.ent_named("a").unwrap();
    let part = Part::around(&sk, a);
    assert_eq!(sk.free_vars.len(), 2);
    for (name, &p) in &sk.free_vars {
        let mine = part.sketch.free_vars[name] as usize;
        assert_eq!(part.sketch.params[mine].value.to_bits(), sk.params[p as usize].value.to_bits());
    }
    drag(&sk, a, "chain");
}

/// A bound held all along a curve brings the curve, so a `least` that stands on one is met in the
/// part (§9.13): the leg slides whole, its rods the flattest's still, where they gave to follow the
/// pointer.
#[test]
fn a_least_along_a_curve_is_kept_by_a_drag() {
    let (e, sk) = loosened("generation/flattest_stride.sv", "fix((0, 0)) axle");
    let axle = e.map.ent_named("axle").unwrap();
    let mut after = sk.clone();
    let (x, y) = sk.point_xy(axle.i());
    let mut d = PlanDrag::new(&after, axle.i(), x, y, None, 0.05);
    assert!(d.move_to(&mut after, None, x + 2.0, y).success);
    assert!((after.point_xy(axle.i()).0 - x - 2.0).abs() < 1e-6);
    for (name, &p) in &sk.free_vars {
        let (was, is) = (sk.params[p as usize].value, after.params[p as usize].value);
        assert!((was - is).abs() < 1e-3, "{name} went from {was} to {is}");
    }
}

/// The value of the drawing's `least`, and of the one found afresh where it stands.
fn least_and_found(sk: &Sketch) -> (f64, f64) {
    let cid = least::stated(sk)[0];
    let value = |sk: &Sketch| least::value(sk, cid).unwrap().0;
    let mut again = sk.clone();
    again.constraints.retain(|c| !c.soft);
    again.leasts.clear();
    assert!(least::settle(&mut again), "{:?}", again.leasts);
    (value(sk), value(&again))
}

/// A `least` along a curve is asked for where each frame ends, and found again only where it is not
/// there (#1761): the leg slid whole keeps the one it had, and a drag starts from the document's.
/// Let go, it is met in full, and the document has it for the next drag.
#[test]
fn a_least_that_stands_is_not_found_again_until_the_drag_is_let_go() {
    let (e, sk) = loosened("generation/flattest_stride.sv", "fix((0, 0)) axle");
    let axle = e.map.ent_named("axle").unwrap().i();
    let mut after = sk.clone();
    let (x, y) = sk.point_xy(axle);
    let mut d = PlanDrag::new(&after, axle, x, y, None, 0.05);
    let of = |d: &PlanDrag| d.part().unwrap().sketch.leasts.clone();
    assert_eq!((of(&d).len(), of(&d)[0].carried), (1, false), "read off the document's");
    for k in 1..=5 {
        let to = f64::from(k);
        assert!(d.move_to(&mut after, None, x + to, y - 0.6 * to).success);
        assert!(of(&d)[0].carried, "move {k} found it again");
        let (is, found) = least_and_found(&d.part().unwrap().sketch);
        assert!((is - found).abs() < 1e-8, "move {k}: {is} and not {found}");
    }
    d.settle(&mut after);
    assert!(!of(&d)[0].carried && after.leasts.len() == 1);
    assert!((after.point_xy(axle).0 - x - 5.0).abs() < 1e-6);
    let next = PlanDrag::new(&after, axle, x + 5.0, y - 3.0, None, 0.05);
    assert_eq!(of(&next).len(), 1, "the next drag starts from it");
}

/// And it is found again where a frame ends off it: a rod of the foot half a millimetre longer, and
/// the band wider than it need be.
#[test]
fn a_least_a_frame_leaves_is_found_again() {
    let (e, sk) = loosened("generation/flattest_stride.sv", "fix((0, 0)) axle");
    let (was, eps) = (sk.get_x(), least_and_found(&sk).0);
    let rod = e.map.ent_named("leg.lh").unwrap().i();
    let (p, q) = (sk.lines[rod].p1 as usize, sk.lines[rod].p2 as usize);
    let long = |sk: &Sketch| {
        let (p, q) = (sk.point_xy(p), sk.point_xy(q));
        (q.0 - p.0).hypot(q.1 - p.1)
    };
    let mut off = sk.clone();
    off.leasts.clear();
    let id = off.add(Constraint::distance(EntRef::point(p), EntRef::point(q), long(&sk) + 0.5));
    off.constraints.retain(|c| c.kind != CKind::Least && c.bound.is_none());
    assert!(solve(&mut off, SolveOpts::default()).success);
    off.remove(id);
    let mut there = sk.clone();
    there.set_x(&off.get_x());
    assert!(least::follow(&mut there, &was), "a least that is not there was let stand");
    assert!((long(&there) - long(&sk)).abs() < 1e-3 && !there.leasts[0].carried);
    assert!((least_and_found(&there).0 - eps).abs() < 1e-6);
}

/// **A frame that does not solve leaves the drawing where the last one did**: the bend a clothoid
/// ends in, pulled past what turning the straight it starts along can bring it to.  The straight ran
/// off to 9·10⁹ mm, every later frame stayed there, and so did the drawing let go (#1761).
#[test]
fn a_frame_that_does_not_solve_leaves_the_drawing_where_it_did() {
    let e = without("rates/clothoid.sv", "fix((-40mm, 0mm)) x");
    let mut sk = e.sketch.clone();
    let p = sk.points[e.map.ent_named("x").unwrap().i()].clone();
    sk.params[p.x as usize].value = 3.8781221946532956;
    sk.params[p.y as usize].value = 1.1438441920664597;
    let bend = sk.circles[e.map.ent_named("bend").unwrap().i()].center as usize;
    assert!(solve(&mut sk, SolveOpts::default()).settled());
    let ((x, y), far) = (sk.point_xy(bend), 3.0 * sk.extent());
    let mut d = PlanDrag::new(&mut sk, bend, x, y, None, 0.05);
    let holds = |sk: &Sketch| {
        let mut sys = System::new(sk);
        let z = sys.z0(sk);
        assert!(sys.max_relative_residual(&z) < 1e-6 && sk.extent() < far, "{}", sk.extent());
    };
    let mut held = false;
    for to in [0.3, 0.7, 1.0] {
        let r = d.move_to(&mut sk, None, x + 22.8 * to, y - 7.6 * to);
        assert!(r.success, "{to}: {}", r.message);
        held |= r.message.contains("held where it last solved");
        holds(&sk);
    }
    assert!(held, "it was never pulled past where it goes");
    d.settle(&mut sk);
    holds(&sk);
}

/// The page solves and draws a drawing whose text says something wrong: one whose laid rails lost
/// their plane, one whose curve lost the number it is written over, and one whose curve is not
/// made, its instance given what is no number (#1854).
#[test]
fn a_drawing_that_says_something_wrong_is_still_solved() {
    for (name, gone, instead, said) in [
        ("developable/offset_adapter.sv", "blank := plane", "", "laid flat in a plane"),
        ("rates/clothoid.sv", "cl := Clothoid(o, straight, A: A, s: 0mm)",
         "cl := Clothoid(o, straight, s: 0mm)", "`cl.A` is left unknown"),
        ("rates/clothoid.sv", "A := 50mm", "", "`A` is not a number here"),
    ] {
        let e = saying(name, gone, instead);
        assert!(e.errors().any(|d| d.message.contains(said)), "{name}");
        solve(&mut e.sketch.clone(), SolveOpts::default());
    }
}

/// A laid rail copied onto another drawing is laid from its own panel, wherever the copy numbers
/// it.
#[test]
fn a_laid_rail_is_copied_with_its_panel() {
    let (_, sk) = loosened("developable/offset_adapter.sv", "xl angle(-40deg) seam_at");
    let mut onto = Sketch::new();
    for k in 0..3 {
        let p = onto.point(k as f64, 7.0, false, "");
        let q = onto.point(9.0, k as f64, false, "");
        onto.line(p, q);
        onto.circle(p, 1.0 + k as f64, "");
    }
    graft_onto(&mut onto, &sk, (0.0, 0.0));
    let laid = |sk: &Sketch| -> Vec<Vec<f64>> {
        (0..sk.curves.len()).filter_map(|i| sk.developed_consts(i)).collect()
    };
    assert_eq!(laid(&sk).len(), 2);
    assert_eq!(laid(&sk), laid(&onto));
}

/// **Every number a part may move is one of the document's, standing where the document has it**:
/// how a tangency's contact moves (§6.21) was neither, so a drag of two cones touching left the
/// document's rows of it off, each frame called good.
fn every_number_is_the_documents(_: &str, _: &Program, e: &Elaborated) -> Option<String> {
    let mut sk = e.sketch.clone();
    solve(&mut sk, SolveOpts::default());
    let step = sk.points.len().div_ceil(6).max(1);
    // (a hidden point is made again from where the point it lifts stands: the same to a solve)
    let near = 1e-6 * sk.extent().max(1.0);
    (0..sk.points.len()).step_by(step).find_map(|p| {
        let part = Part::around(&sk, EntRef::point(p));
        let of: BTreeMap<usize, usize> = part.numbers().iter().copied().collect();
        (0..part.sketch.params.len()).filter(|&q| !part.sketch.params[q].fixed).find_map(|q| {
            let mine = &part.sketch.params[q];
            match of.get(&q) {
                None => Some(format!("moves `{}`, none of its own, with point {p}", mine.name)),
                Some(&d) if !((sk.params[d].value - mine.value).abs() <= near) => Some(format!(
                    "has `{}` at {}, and the part of point {p} at {}", mine.name,
                    sk.params[d].value, mine.value)),
                _ => None,
            }
        })
    })
}

#[test]
fn a_part_moves_no_number_but_the_documents() {
    held_of(sampled, every_number_is_the_documents);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier: every document")]
fn every_part_moves_no_number_but_the_documents() {
    held_of(|_, _| true, every_number_is_the_documents);
}

/// **A frame that runs a contact into the next span of its spline ends on that span**: the pair is
/// compiled again there, and it was not solved again, so the point stood off the curve by the
/// distance between two polynomials.
#[test]
fn a_contact_dragged_over_a_knot_stays_on_its_spline() {
    let (_, sk) = loosened("lofts/bottle.sv", "fix((apart, 0mm)) base2");
    drag(&sk, EntRef::point(26), "bottle");
}

/// **A drag of two sets that touch keeps them touching** (§6.21), how each contact moves with it.
#[test]
fn a_tangency_dragged_is_one_after() {
    let (_, sk) = loosened("hypoid_pitch_cones.sv", "fix((0, 0)) M");
    drag(&sk, EntRef::point(0), "cones");
}

/// **A curve between an arc and a line is weighed by the arc as a drag moves it** ([0.379]): the arc
/// is in the part, and the document's curve is weighed again by where the frame left it.
#[test]
fn a_curve_beside_an_arc_is_weighed_by_the_arc_dragged() {
    let name = "lofts/square_to_arcs.sv";
    let (_, sk) = solved(name, saying(
        name, "b1 := fix((r * cos(start + 90deg), r * sin(start + 90deg))) point",
        "  b1 := point hint((r * cos(start + 90deg), r * sin(start + 90deg)))"));
    let b1 = sk.arcs[0].end as usize;
    let weights = |sk: &Sketch| -> Vec<_> { sk.splines.iter().map(|s| s.weights.clone()).collect() };
    let after = drag(&sk, EntRef::point(b1), "square_to_arcs");
    assert_ne!(weights(&after), weights(&sk));
    let mut again = after.clone();
    again.weigh_beside();
    assert_eq!(weights(&after), weights(&again));
}

/// **An unknown a curve reads is in the part with it**, though the one row naming it is let go of
/// and states nothing there: the curve's rows came a column short.
#[test]
fn an_unknown_only_a_curve_reads_comes_with_the_curve() {
    let path = crate::guarantees::examples().join("generation/dwell.sv");
    let text = std::fs::read_to_string(&path).unwrap();
    let mut sk = elaborate(&crate::guarantees::linked(&text, "dwell.sv", path.parent().unwrap()))
        .sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let row = sk.constraints.iter()
        .position(|c| c.free.as_ref().is_some_and(|f| f.param == sk.free_vars["bar.ap"])).unwrap();
    sk.constraints[row].claim = true;
    for p in 0..sk.points.len() {
        System::new(&Part::around(&sk, EntRef::point(p)).sketch);
    }
}

/// **A line taken out of a document leaves one the page can open and drag**: whatever the text now
/// says, wrong things too, it is elaborated, solved and a drag of it begun with no panic, which
/// would take the page down; and where it says nothing wrong and is solved, every frame a drag
/// calls good is a drawing.  `most` lines in turn, `points` points of what each leaves.
fn cut_and_dragged(name: &str, e: &Elaborated, most: usize, points: usize) -> Option<String> {
    // what a scenario or a measure drives is the document's alone, and `solventc`'s to drive
    // (`CKind::of_source`): no part carries it
    if e.sketch.constraints.iter().any(|c| c.kind.of_source() && c.states_rows()) {
        return None;
    }
    let path = crate::guarantees::examples().join(name);
    let text = std::fs::read_to_string(&path).unwrap();
    let whole = crate::guarantees::linked(&text, name, path.parent().unwrap());
    let lines: Vec<&str> = text.split_inclusive('\n').collect();
    let says = |l: &str| !l.is_empty() && !l.starts_with("//") && !l.starts_with("use ");
    let at: Vec<usize> = (0..lines.len()).filter(|&k| says(lines[k].trim())).collect();
    at.iter().step_by(at.len().div_ceil(most).max(1)).find_map(|&k| {
        let kept: String =
            lines.iter().enumerate().filter(|(i, _)| *i != k).map(|(_, l)| *l).collect();
        let (mut prog, errors) = syntax::parse(&kept);
        if !errors.is_empty() || !modules::relink(&mut prog, &whole).is_empty() {
            return None;
        }
        let gone = lines[k].trim();
        let tried = std::panic::catch_unwind(|| {
            let e = elaborate(&prog);
            let mut stood = e.sketch.clone();
            let good = solve(&mut stood, SolveOpts::default()).success
                && e.errors().next().is_none();
            let movable: BTreeSet<u32> =
                diagnose::movable(&mut stood.clone(), diagnose::NUMERIC_MAX).into_iter().collect();
            let free: Vec<usize> = (0..stood.points.len())
                .filter(|&p| stood.points[p].z.is_none())
                .filter(|&p| stood.point_params(p).iter().any(|x| movable.contains(x))).collect();
            free.iter().step_by(free.len().div_ceil(points).max(1)).find_map(|&p| {
                let mut sk = stood.clone();
                let (x, y) = sk.point_xy(p);
                let mut drag = PlanDrag::new(&sk, p, x, y, None, 0.05);
                let to = x + 0.02 * stood.extent();
                if !drag.move_to(&mut sk, None, to, y).success || !good {
                    return None;
                }
                // (a `least`'s rows are the part's, taken again there at each frame)
                sk.leasts.clear();
                let mut sys = System::new(&sk);
                let z = sys.z0(&sk);
                let off = sys.max_relative_residual(&z);
                (!(off < 2e-6)).then(|| format!("is off by {off:.0e} with point {p} dragged"))
            })
        });
        match tried {
            Ok(None) => None,
            Ok(Some(why)) => Some(format!("{why}, `{gone}` taken out")),
            Err(_) => Some(format!("panics with `{gone}` taken out")),
        }
    })
}

#[test]
fn a_line_taken_out_leaves_a_drawing_that_drags() {
    held_of(sampled, |name, _, e| cut_and_dragged(name, e, 3, 2));
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: every document, more lines of each")]
fn every_line_taken_out_leaves_a_drawing_that_drags() {
    held_of(|_, _| true, |name, _, e| {
        if HEAVY.contains(&name) { cut_and_dragged(name, e, 3, 1) }
        else { cut_and_dragged(name, e, 24, 4) }
    });
}
