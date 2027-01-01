use gcs_core::constraints::{Arg, CKind, Constraint, SpecKind};
use gcs_core::diagnose::{
    diagnose, diagnose_found, distance_rigidity, minimal_conflict_set, summary, Conflict, DiagnoseOptions,
    Searched, State,
};
use gcs_core::examples;
use gcs_core::fixtures::level;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::newton::Method;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::system::System;

fn names(sk: &Sketch, ps: &[u32]) -> Vec<String> {
    let mut v: Vec<String> = ps.iter().map(|&p| sk.params[p as usize].name.clone()).collect();
    v.sort();
    v
}

#[test]
fn dof_counts_what_can_actually_move_not_what_the_matching_sees() {
    let mut sk = examples::altitudes();
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.geometric_dependency, 1);
    assert_eq!(d.structural_dof, 2); // what the matching alone believes
    assert_eq!(d.dof, 3); // what is actually free to move
    assert_eq!(d.dof, d.n_params as i64 - d.numeric_rank.unwrap() as i64);
    assert!(d.under_params.len() as i64 >= d.dof);
}

#[test]
fn redundancy_the_matching_cannot_see_is_counted_and_named_as_implied() {
    // the altitudes concur: a theorem among pure relations.  Counted (DOF is the truth), named
    // (any of the six could go), but not `over` — nothing can ever break it, so there is nothing
    // to fix and no reason to paint the sketch red
    let mut sk = examples::altitudes();
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.structural_n_redundant, 0);
    assert_eq!(d.n_redundant, 1);
    assert_eq!(d.status, State::Under);
    assert!(d.over.is_empty());
    assert_eq!(d.implied.len(), 6);
    let mut kinds: Vec<&str> =
        d.implied.iter().map(|&c| sk.constraint(c).unwrap().type_name()).collect();
    kinds.sort();
    assert_eq!(kinds, ["Perpendicular", "Perpendicular", "Perpendicular", "PointOnLine", "PointOnLine", "PointOnLine"]);
    assert!(d.entity_state.values().all(|&s| s != State::Over));
    let implied: std::collections::BTreeSet<u32> = d.implied.iter().copied().collect();
    let w = diagnose(&mut sk, DiagnoseOptions { witness: true, ..Default::default() }).witness.unwrap();
    assert!(!w.dependencies.is_empty());
    let dep = &w.dependencies[0];
    assert!(implied.contains(&dep.constraint));
    assert!(dep.implied_by.iter().all(|c| implied.contains(c)));
}

#[test]
fn a_relation_only_theorem_is_implied_not_over() {
    // two arcs on one centre, the centre on a line, equal radii, and an endpoint of each mirrored
    // about the line.  Mirroring about a line through the centre preserves distance to it, so
    // EqualRadius follows — and so does the centre being on the line (it is on the chord's
    // perpendicular bisector).  Each is wholly implied, neither involves a dimension: the user
    // can drag the sketch anywhere and it stays consistent, so this is a remark, not a fault.
    let mut sk = Sketch::new();
    let a = sk.point(-20.0, 0.0, false, "a");
    let b = sk.point(40.0, 0.0, false, "b");
    let line = sk.line(a, b);
    let centre = sk.point(10.0, 0.0, true, "c");
    let (s1, e1) = (sk.point(18.0, 6.0, false, "s1"), sk.point(4.0, 8.0, false, "e1"));
    let (s2, e2) = (sk.point(4.0, -8.0, false, "s2"), sk.point(18.0, -6.0, false, "e2"));
    let arc1 = sk.arc(centre, s1, e1, "arc1");
    let arc2 = sk.arc(centre, s2, e2, "arc2");
    let on_line = sk.add(Constraint::new(
        CKind::PointOnLine,
        vec![Arg::Ent(EntRef::point(centre)), Arg::Ent(EntRef::line(line))],
    ));
    let equal = sk.add(Constraint::new(
        CKind::EqualRadius,
        vec![Arg::Ent(EntRef::arc(arc1)), Arg::Ent(EntRef::arc(arc2))],
    ));
    sk.add(Constraint::new(
        CKind::Symmetric,
        vec![
            Arg::Ent(EntRef::point(s2)),
            Arg::Ent(EntRef::point(e1)),
            Arg::Ent(EntRef::line(line)),
        ],
    ));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.geometric_dependency, 1);
    assert_eq!(d.n_redundant, 1);
    assert_eq!(d.status, State::Under);
    assert!(d.over.is_empty());
    let implied: std::collections::BTreeSet<u32> = d.implied.iter().copied().collect();
    assert_eq!(implied, [on_line, equal].into_iter().collect());
    assert!(d.violated.is_empty());
    assert!(d.entity_state.values().all(|&s| s != State::Over));
}

#[test]
fn a_dependency_that_involves_a_dimension_is_still_over() {
    // the same kind of theorem — two equal distances make EqualLength follow — but the rows
    // that take part carry dimensions, and editing either of them is a conflict.  That is worth
    // flagging now, and the relation the dimensions imply is named along with them.
    let mut sk = Sketch::new();
    let p = sk.point(0.0, 0.0, true, "p");
    let q = sk.point(5.0, 0.0, false, "q");
    let r = sk.point(5.0, 5.0, false, "r");
    let (l1, l2) = (sk.line(p, q), sk.line(q, r));
    sk.add(Constraint::distance(EntRef::point(p), EntRef::point(q), 5.0));
    sk.add(Constraint::distance(EntRef::point(q), EntRef::point(r), 5.0));
    let equal =
        sk.add(Constraint::two_line(CKind::EqualLength, EntRef::line(l1), EntRef::line(l2)));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.geometric_dependency, 1);
    assert_eq!(d.status, State::Over);
    assert_eq!(d.over.len(), 3);
    assert!(d.over.contains(&equal));
    assert!(d.implied.is_empty());
}

#[test]
fn implied_and_over_are_told_apart_per_constraint_not_per_sketch() {
    // both of the above in one sketch: the left null space then mixes a theorem with a fragile
    // dependency, and each constraint still has to land on its own side
    let mut sk = Sketch::new();
    let a = sk.point(-20.0, 0.0, false, "a");
    let b = sk.point(40.0, 0.0, false, "b");
    let line = sk.line(a, b);
    let centre = sk.point(10.0, 0.0, true, "c");
    let (s1, e1) = (sk.point(18.0, 6.0, false, "s1"), sk.point(4.0, 8.0, false, "e1"));
    let (s2, e2) = (sk.point(4.0, -8.0, false, "s2"), sk.point(18.0, -6.0, false, "e2"));
    let arc1 = sk.arc(centre, s1, e1, "arc1");
    let arc2 = sk.arc(centre, s2, e2, "arc2");
    let on_line = sk.add(Constraint::new(
        CKind::PointOnLine,
        vec![Arg::Ent(EntRef::point(centre)), Arg::Ent(EntRef::line(line))],
    ));
    let equal_r = sk.add(Constraint::new(
        CKind::EqualRadius,
        vec![Arg::Ent(EntRef::arc(arc1)), Arg::Ent(EntRef::arc(arc2))],
    ));
    sk.add(Constraint::new(
        CKind::Symmetric,
        vec![
            Arg::Ent(EntRef::point(s2)),
            Arg::Ent(EntRef::point(e1)),
            Arg::Ent(EntRef::line(line)),
        ],
    ));
    let p = sk.point(100.0, 0.0, true, "p");
    let q = sk.point(105.0, 0.0, false, "q");
    let r = sk.point(105.0, 5.0, false, "r");
    let (l1, l2) = (sk.line(p, q), sk.line(q, r));
    let d1 = sk.add(Constraint::distance(EntRef::point(p), EntRef::point(q), 5.0));
    let d2 = sk.add(Constraint::distance(EntRef::point(q), EntRef::point(r), 5.0));
    let equal_l =
        sk.add(Constraint::two_line(CKind::EqualLength, EntRef::line(l1), EntRef::line(l2)));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.geometric_dependency, 2);
    assert_eq!(d.status, State::Over);
    let set = |v: &[u32]| v.iter().copied().collect::<std::collections::BTreeSet<u32>>();
    assert_eq!(set(&d.implied), set(&[on_line, equal_r]));
    assert_eq!(set(&d.over), set(&[d1, d2, equal_l]));
}

#[test]
fn a_theorem_that_tips_the_matching_still_reads_implied_not_over() {
    // A rectangle drawn with three perpendiculars *and* two horizontals and two verticals —
    // three of the seven follow from the others.  With one side dimensioned the matching still
    // places every equation, so the theorem is caught numerically; dimensioning the second side
    // tips the count (nine equations on eight coordinates), and the structural over-block blames
    // the whole rectangle, both side lengths included.  The dependency the numbers see lives on
    // the seven angular relations alone: a theorem, so nothing is over, neither dimension is
    // named, and the sketch stays under — it can still translate.
    let mut sk = Sketch::new();
    let a = sk.point(167.7, 4.83, false, "a");
    let b = sk.point(175.3, 4.83, false, "b");
    let c = sk.point(175.3, -35.2, false, "c");
    let d = sk.point(167.7, -35.2, false, "d");
    let (top, right, bottom, left) = (sk.line(a, b), sk.line(b, c), sk.line(c, d), sk.line(d, a));
    let mut angular = Vec::new();
    for (l1, l2) in [(top, right), (right, bottom), (bottom, left)] {
        let pp = Constraint::two_line(CKind::Perpendicular, EntRef::line(l1), EntRef::line(l2));
        angular.push(sk.add(pp));
    }
    angular.push(level(&mut sk, left, "u"));
    angular.push(level(&mut sk, right, "u"));
    angular.push(level(&mut sk, bottom, "v"));
    angular.push(level(&mut sk, top, "v"));
    sk.add(Constraint::distance(EntRef::point(b), EntRef::point(c), 40.0));
    sk.add(Constraint::distance(EntRef::point(a), EntRef::point(b), 25.0));
    let res = solve(&mut sk, SolveOpts::default());
    assert!(res.success, "{}", res.message);
    let dg = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(dg.status, State::Under);
    assert!(dg.over.is_empty());
    assert_eq!(dg.geometric_dependency, 2);
    assert_eq!(dg.n_redundant, 3);
    let implied: std::collections::BTreeSet<u32> = dg.implied.iter().copied().collect();
    assert_eq!(implied, angular.iter().copied().collect());
    assert!(dg.entity_state.values().all(|&s| s != State::Over));
}

#[test]
fn a_dependency_with_nothing_to_remove_is_not_called_over_constrained() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, false, "a");
    let centre = sk.point(10.0, 0.0, false, "c");
    let line = sk.line(a, centre);
    let s = sk.point(13.0, 4.0, false, "s");
    let e = sk.point(13.0, -4.0, false, "e");
    let arc = sk.arc(centre, s, e, "arc");
    let _ = arc;
    sk.add(Constraint::new(
        CKind::Symmetric,
        vec![
            Arg::Ent(EntRef::point(s)),
            Arg::Ent(EntRef::point(e)),
            Arg::Ent(EntRef::line(line)),
        ],
    ));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.geometric_dependency, 1);
    assert_eq!(d.n_redundant, 1); // the deficiency is real...
    assert!(d.over.is_empty()); // ...but nothing is removable
    assert_eq!(d.status, State::Under);
    assert!(d.dof > 0);
    assert!(d.entity_state.values().all(|&s| s != State::Over));
}

#[test]
fn a_wholly_implied_constraint_is_still_named() {
    let mut sk = examples::truss(4, 20.0, 15.0, true);
    let (ax, ay) = sk.point_xy(0);
    let (bx, by) = sk.point_xy(2);
    let extra = sk.add(Constraint::distance(
        EntRef::point(0),
        EntRef::point(2),
        (ax - bx).hypot(ay - by),
    ));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Over);
    assert_eq!(d.n_redundant, 1);
    assert!(d.over.contains(&extra));
}

#[test]
fn well_constrained_examples() {
    for name in ["rect_fillets", "slotted_link", "truss"] {
        let mut sk = examples::example(name).unwrap();
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!(d.status, State::Well, "{name}");
        assert_eq!((d.dof, d.n_redundant), (0, 0), "{name}");
        assert!(d.warnings.is_empty(), "{name}: {:?}", d.warnings);
        assert!(d.entity_state.values().all(|&s| s == State::Well), "{name}");
    }
}

#[test]
fn conflict_set_is_the_two_distances() {
    let mut sk = examples::rect_fillets(100.0, 60.0, 10.0, 0.0);
    // the width the case states, and a second number on the *same pair*: what makes this a
    // minimal conflict of two is that both name one length, not that both are lengths
    let stated = sk
        .constraints
        .iter()
        .find(|c| c.kind == CKind::Distance && (c.args[2].num() - 100.0).abs() < 1e-9)
        .expect("the width dimension")
        .clone();
    let width = stated.id;
    let (p1, p2) = (stated.args[0].ent(), stated.args[1].ent());
    let extra = sk.add(Constraint::distance(p1, p2, 50.0));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict);
    assert_eq!(d.n_redundant, 1);
    let conf: std::collections::BTreeSet<u32> = d.conflicts.clone().unwrap().into_iter().collect();
    assert_eq!(conf, [extra, width].into_iter().collect());
    assert_eq!(d.entity_state[&p1], State::Conflict, "the points the two numbers measure between");
    assert_eq!(d.entity_state[&p2], State::Conflict);
}

#[test]
fn under_constrained_reports_free_params_and_components() {
    let mut sk = examples::slotted_link(80.0, 15.0, 6.0);
    sk.constraints.retain(|c| c.kind != CKind::Distance);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Under);
    assert_eq!(d.dof, 1);
    assert_eq!(names(&sk, &d.under_params), ["b1.x", "c2.x", "t2.x"]);
    let su = names(&sk, &d.structural_under_params);
    assert!(su.contains(&"c2.x".to_string()) && su.contains(&"c2.y".to_string()));
    let mut dofs: Vec<i64> = d.components.iter().map(|c| c.dof).collect();
    dofs.sort();
    assert_eq!(dofs, [0, 0, 1]);
    assert_eq!(d.entity_state[&EntRef::point(1)], State::Under);
    assert_eq!(d.entity_state[&EntRef::point(0)], State::Well);
}

#[test]
fn null_space_pins_the_left_side_of_an_undimensioned_rect() {
    let mut sk = examples::rect_fillets_under();
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 1);
    assert_eq!(names(&sk, &d.under_params), ["b2.x", "c_br.x", "c_tr.x", "r1.x", "r2.x", "t1.x"]);
    assert_eq!(d.entity_state[&EntRef::line(3)], State::Well);
    assert_eq!(d.entity_state[&EntRef::arc(2)], State::Well);
    assert_eq!(d.entity_state[&EntRef::arc(3)], State::Well);
    for i in 0..3 {
        assert_eq!(d.entity_state[&EntRef::line(i)], State::Under);
    }
}

#[test]
fn theorem_type_dependency_is_logged() {
    let mut sk = examples::polygon_chain(8, 50.0);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.numeric_rank, Some(d.structural_rank - 1));
    assert!(!d.warnings.is_empty());
}

#[test]
fn minimal_conflict_set_on_an_infeasible_triangle() {
    let mut sk = examples::impossible_triangle();
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.n_redundant, 0); // the graph sees nothing wrong...
    assert_eq!(d.status, State::Conflict); // ...but the numbers do
    let conf = minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60);
    assert!((2..=3).contains(&conf.len()));
    assert!(conf.iter().all(|&c| sk.constraint(c).unwrap().kind == CKind::Distance));
}

/// A bar of `n` equal links pinned at one end, its other end held `reach` from there, the links
/// jointed at one side of the straight line; and the ids of its rows.
fn chain(n: usize, reach: f64) -> (Sketch, Vec<u32>) {
    let mut sk = Sketch::new();
    let ps: Vec<usize> = (0..=n)
        .map(|i| sk.point(i as f64 * 10.0, if i % 2 == 1 { 3.0 } else { 0.0 }, i == 0, &format!("p{i}")))
        .collect();
    let rows = ps.windows(2).map(|w| (w[0], w[1], 10.0)).chain([(ps[0], ps[n], reach)]);
    let rows: Vec<_> = rows.map(|(a, b, d)| Constraint::distance(EntRef::point(a), EntRef::point(b), d)).collect();
    let ids = rows.into_iter().map(|c| sk.add(c)).collect();
    (sk, ids)
}

/// A conflict among many rows that hold is found to be just its own: a triangle that cannot close
/// at the far end of a chain, whichever place in the order the rows are given.
#[test]
fn a_conflict_among_many_rows_is_its_own_rows() {
    for turn in [0, 7, 20] {
        let (mut sk, mut ids) = chain(20, 150.0);
        let at = |i: usize| EntRef::point(i);
        let own = [
            sk.add(Constraint::distance(at(20), at(18), 25.0)),
            ids[18],
            ids[19],
        ];
        ids.push(own[0]);
        ids.rotate_left(turn);
        let mut found = minimal_conflict_set(&mut sk, Some(&ids), 1e-6, Method::DogLeg, 60);
        found.sort_unstable();
        let mut own = own.to_vec();
        own.sort_unstable();
        assert_eq!(found, own, "turned by {turn}");
    }
}

/// **A page leaves the conflict search to another** (`DiagnoseOptions::behind`): the diagnosis says it
/// is called for and blames nothing; given what the search found (`diagnose_found`) it is the one
/// that searched itself, whether or not there is a conflict; and where nothing is violated none is
/// called for.
#[test]
fn a_search_left_to_another_is_read_with_the_rest() {
    let told = |d: &gcs_core::diagnose::Diagnosis| {
        (d.status, d.conflicts.clone(), d.entity_state.clone(), summary(d))
    };
    // a chain that cannot reach; one that can, lying straight, where no trial moves it; one that does
    for (reach, conflict, solved) in [(70.0, true, false), (45.0, false, false), (45.0, false, true)] {
        let (mut sk, _) = chain(6, reach);
        if !conflict && !solved {
            for i in 0..=6 {
                let y = sk.points[i].y as usize;
                sk.params[y].value = 0.0;
            }
        }
        let settled = solved && solve(&mut sk, SolveOpts::default()).settled();
        assert_eq!(settled, solved);
        let whole = DiagnoseOptions { settled: true, ..DiagnoseOptions::default() };
        let opts = DiagnoseOptions { behind: true, ..whole };
        let d = diagnose(&mut sk, opts);
        assert_eq!((d.searching, d.status == State::Unsolved), (!solved, !solved), "{}", summary(&d));
        let asked = diagnose(&mut sk, whole);
        assert_eq!(asked.conflicts.as_ref().is_some_and(|c| !c.is_empty()), conflict);
        if solved {
            assert_eq!(told(&d), told(&asked));
            continue;
        }
        assert!(d.conflicts.is_none() && summary(&d).contains("still being looked for"), "{}", summary(&d));
        let mut sys = System::new(&mut sk);
        let conflict = asked.conflicts.clone().map(|rows| Conflict { rows, turns: Vec::new() });
        let found = Searched { conflict, ..Searched::default() };
        let d = diagnose_found(&mut sk, &mut sys, opts, Some(&found));
        assert!(!d.searching);
        assert_eq!(told(&d), told(&asked));
    }
}

/// **Nothing of the search is solved where it is left to another** (#1787): neither the scratch solve
/// that says whether the drawing is merely unsolved, nor those that ask for a length below nothing.
/// Both took a page 27 s on one drawing.  What the search came to brings their verdicts back (a
/// length's: `found_distance::a_length_met_only_below_nothing_is_said`).
#[test]
fn what_says_whether_to_search_is_left_with_the_search() {
    // consistent, and stood off its answer: only a solve says so
    let (mut sk, _) = chain(6, 45.0);
    let whole = DiagnoseOptions::default();
    let opts = DiagnoseOptions { behind: true, ..whole };
    let asked = diagnose(&mut sk, whole);
    assert_eq!((asked.status, asked.conflicts.is_none()), (State::Unsolved, true));
    let d = diagnose(&mut sk, opts);
    assert!(d.searching && d.conflicts.is_none(), "{}", summary(&d));
    let mut sys = System::new(&mut sk);
    let d = diagnose_found(&mut sk, &mut sys, opts, Some(&Searched::default()));
    assert_eq!((d.searching, summary(&d)), (false, summary(&asked)));
}

/// **A trial that runs out of steps still closing proves nothing**: a chain that does reach, given
/// only a few steps at a time, names no conflict; one that cannot reach names every link.  (Of two,
/// neither may be taken, the step still being cut to size.)
#[test]
fn a_trial_out_of_steps_is_no_conflict() {
    let (mut sk, _) = chain(6, 45.0);
    for steps in 3..=12 {
        let set = minimal_conflict_set(&mut sk, None, 1e-9, Method::DogLeg, steps);
        assert!(set.is_empty(), "{steps}: {set:?}");
    }
    let (mut sk, ids) = chain(6, 70.0);
    assert_eq!(minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60).len(), ids.len());
}

/// **A trial at rest in a bad place proves nothing either**: a chain that does reach, seeded along
/// a straight line, where every trial of it is at rest by symmetry, is not blamed; not beside a
/// triangle that cannot close, which is.  Of two that cannot, one is named.
#[test]
fn a_trial_at_rest_in_a_bad_place_is_no_conflict() {
    let straight = |reach: f64| {
        let (mut sk, _) = chain(4, reach);
        for i in 0..=4 {
            let y = sk.points[i].y as usize;
            sk.params[y].value = 0.0;
        }
        sk
    };
    let mut sk = straight(25.0);
    assert_eq!(minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60), []);
    for (reach, whose) in [(25.0, 1), (55.0, 2)] {
        let mut sk = straight(reach);
        let chain = sk.hard_ids();
        let ps: Vec<usize> =
            [(100.0, 0.0), (130.0, 0.0), (110.0, 9.0)].iter().map(|p| sk.point(p.0, p.1, false, "t")).collect();
        let sides: Vec<u32> = [(0, 1, 30.0), (1, 2, 10.0), (2, 0, 10.0)].iter()
            .map(|&(a, b, d)| sk.add(Constraint::distance(EntRef::point(ps[a]), EntRef::point(ps[b]), d)))
            .collect();
        let mut set = minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60);
        set.sort_unstable();
        assert!(set == sides || whose == 2 && set == chain, "{reach}: {set:?}");
    }
}

/// A trial whose residual is no number shows nothing, and ends: a strip shorter than its ends are
/// far apart, whose turning the solve cannot read, is left unsolved with no statement blamed.
#[test]
fn a_trial_that_comes_to_no_number_ends() {
    let src = "unit mm\nuse std\nin std.front {\n  a := fix((0mm, 0mm)) point\n  b := point hint((70, 0))\n  \
         strip := curve(a, b)\n  length(50mm) strip\n}\n\
         strip minimizes integral(kappa^2 over (p, t, kappa))\n";
    let mut sk = crate::common::build(src).sketch.clone();
    let settled = solve(&mut sk, SolveOpts::default()).settled();
    let d = diagnose(&mut sk, DiagnoseOptions { settled, ..DiagnoseOptions::default() });
    assert_eq!((d.status, d.conflicts), (State::Unsolved, Some(vec![])));
}

/// **Of a drawing with many conflicts one is named**, though it solves with none of them alone
/// taken away: ten triangles that cannot close, each apart from the rest.
#[test]
fn of_many_conflicts_one_is_named() {
    let mut sk = Sketch::new();
    let mut sides = Vec::new();
    for k in 0..10 {
        let at = |x: f64, y: f64| (x + 50.0 * k as f64, y);
        let ps: Vec<usize> = [at(0.0, 0.0), at(30.0, 0.0), at(10.0, 9.0)].iter()
            .map(|p| sk.point(p.0, p.1, false, "t")).collect();
        sides.push([(0, 1, 30.0), (1, 2, 10.0), (2, 0, 10.0)].map(|(a, b, d)| {
            sk.add(Constraint::distance(EntRef::point(ps[a]), EntRef::point(ps[b]), d))
        }));
    }
    let mut set = minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60);
    set.sort_unstable();
    assert!(sides.iter().any(|s| s[..] == set[..]), "{set:?}");
}

/// A frame that closes in another shape than its seeds' is not contradictory: `k33` with one bar
/// made half as long again, or half as long, meets every length, from starts near that shape.
#[test]
fn a_frame_that_closes_in_another_shape_is_no_conflict() {
    let src = include_str!("../../examples/k33.sv");
    for (was, now) in [("37.735925", "56.6039"), ("46.690470", "23.3452"), ("66.483081", "83.1039")] {
        assert_eq!(src.matches(was).count(), 1, "{was}");
        let mut sk = crate::common::build(&src.replace(was, now)).sketch.clone();
        let settled = solve(&mut sk, SolveOpts::default()).settled();
        let d = diagnose(&mut sk, DiagnoseOptions { settled, ..DiagnoseOptions::default() });
        assert!(!settled && d.status == State::Unsolved, "{now}: {:?}", d.status);
        assert_eq!(d.conflicts, Some(vec![]), "{now}");
    }
}

/// What the drawing `src`, with `was` written `now` in it, is blamed for, each statement as the
/// report says it.
fn blamed(src: &str, was: &str, now: &str) -> (State, Vec<String>) {
    assert_eq!(src.matches(was).count(), 1, "{was}");
    let e = crate::common::build(&src.replace(was, now));
    let mut sk = e.sketch.clone();
    let settled = solve(&mut sk, SolveOpts::default()).settled();
    let d = diagnose(&mut sk, DiagnoseOptions { settled, ..DiagnoseOptions::default() });
    let name = |r| e.map.name_of(r).cloned();
    let mut said: Vec<String> = d.conflicts.iter().flatten().map(|&id| {
        gcs_core::io::describe_with(sk.constraint(id).unwrap(), e.map.word_of(id), &name)
    }).collect();
    said.dedup();
    said.extend(d.conflict_turns.iter().filter_map(|k| gcs_core::report::orientation_text(&sk, k, &name)));
    (d.status, said)
}

/// **A linkage that closes only with a triangle the other way round conflicts with the turns stated**
/// (#1763): Jansen's leg with one number changed.  Its rods close in up to 32 shapes, by which way each
/// of its five triangles turns, and enumerated in closed form (circle on circle) none of them has the
/// top, the knee and the back as stated; every two of these are met by some.  No row nor turn of the
/// toe's is needed.
#[test]
fn a_linkage_that_closes_the_other_way_round_names_its_turns() {
    let src = include_str!("../../examples/jansen.sv");
    let changes = [("a := 38 ", "a := 57 "), ("k := 61.9 ", "k := 49.52 "), ("b := 41.5 ", "b := 51.875 "),
                   ("d := 40.1 ", "d := 50.125 ")];
    for (was, now) in changes {
        let (status, said) = blamed(src, was, now);
        assert_eq!(status, State::Conflict, "{now}");
        let mut turns: Vec<&String> = said.iter().filter(|s| s.starts_with("ccw(")).collect();
        turns.sort();
        assert_eq!(turns, ["ccw(leg.pin, pivot, leg.knee)", "ccw(pivot, leg.pin, leg.top)",
                           "ccw(pivot, leg.top, leg.back)"], "{now}");
        assert!(!said.iter().any(|s| s.contains("leg.toe")), "{now}: {said:?}");
        assert!(said.iter().any(|s| s.contains("leg.back distance(39.4) leg.heel")), "{now}: {said:?}");
    }
}

/// **A rod too long to reach is named with what holds its ends** (#1763), though the solve closes on it
/// by a few hundredths a step: at the crank's angle the knee's rod of 92.85 is 7.4 longer than its pin
/// and the rocker's pivot let it be (the triangle inequality), and nothing else of the drawing is said.
#[test]
fn a_rod_too_long_is_named_where_the_solve_closes_slowly() {
    let src = include_str!("../../examples/generation/flattest_stride.sv");
    let (status, said) = blamed(src, "k := 61.9 ", "k := 92.85 ");
    assert_eq!(status, State::Conflict);
    let has = |s: &str| said.iter().any(|t| t.contains(s));
    for needed in ["leg.pin distance(92.85) leg.knee", "pivot distance(39.3) leg.knee", "radius(15) leg.orbit",
                   "leg.datum angle(", "leg.pin coincident leg.orbit", "axle offset("] {
        assert!(has(needed), "{needed}: {said:?}");
    }
    assert_eq!(said.len(), 6, "{said:?}");
}

/// **What is met only as a number runs off is a conflict** (#1763): a circle through three points on one
/// line leaves the less the greater it is, and by one power of its radius, never nothing.  Three points
/// all but on one line it passes through far off, and that is no conflict.
#[test]
fn what_is_met_only_at_infinity_is_a_conflict() {
    let through = |sagitta: f64| {
        let mut sk = Sketch::new();
        let ps = [(0.0, 0.0), (50.0, sagitta), (100.0, 0.0)].map(|(x, y)| sk.point(x, y, true, "p"));
        let c = sk.point(50.0, -40.0, false, "c");
        let k = sk.circle(c, 60.0, "k");
        let rows = ps.map(|p| sk.add(Constraint::point_on_circle(EntRef::point(p), EntRef::circle(k))));
        (sk, rows)
    };
    let (mut sk, rows) = through(0.0);
    let mut set = minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60);
    set.sort_unstable();
    assert_eq!(set, rows);
    // a radius of 12 500, and of 125 000
    for sagitta in [0.1, 0.01] {
        let (mut sk, _) = through(sagitta);
        assert_eq!(minimal_conflict_set(&mut sk, None, 1e-6, Method::DogLeg, 60), [], "{sagitta}");
    }
}

/// **The rope no length brings to its end is named with what holds it there** (#1763): `sag`'s low
/// point asked straight below its post, which a hanging rope's comes to only as its length has no end.
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a minute")]
#[test]
fn a_rope_that_hangs_nowhere_is_named() {
    let src = include_str!("../../examples/sag.sv");
    let (status, mut said) = blamed(src, "a distance(100mm, along: u) b", "a distance(50mm, along: u) b");
    said.sort();
    assert_eq!(status, State::Conflict);
    assert_eq!(said, ["a distance(-30mm, along: v) low", "a distance(50mm, along: u) b",
                      "a distance(50mm, along: u) low", "a horizontal b", "low coincident rope"]);
}

/// **An energy with no least is what conflicts, and is said to have none** (#1763): one that only rises
/// with the curvature, of a strip with an end free to turn, which bends there ever farther.  One that
/// rises here and falls there, or has a corner, is not said to.
#[test]
fn an_energy_with_no_least_is_named() {
    let src = include_str!("../../examples/strip.sv");
    let whole = "integral(kappa^2 over (p, t, kappa))";
    for energy in ["kappa^3", "(kappa^3 + kappa / 1mm^2)", "-1 * kappa^3"] {
        let now = whole.replace("kappa^2", energy);
        let (status, said) = blamed(src, whole, &now);
        assert_eq!(status, State::Conflict, "{energy}");
        assert_eq!(said, [format!("strip minimizes {now}")]);
    }
    for energy in ["(kappa * p.x)", "abs(kappa^3)"] {
        let (_, said) = blamed(src, whole, &whole.replace("kappa^2", energy));
        assert_eq!(said, [""; 0], "{energy}");
    }
    use gcs_core::variational::{extrema, without_least, Extremum};
    let sk = crate::common::build(&src.replace(whole, &whole.replace("kappa^2", "kappa^3"))).sketch.clone();
    assert_eq!(extrema(&sk).iter().map(|v| v.1).collect::<Vec<_>>(), [Extremum::NoLeast]);
    let sk = crate::common::build(src).sketch.clone();
    assert!(without_least(&sk).is_empty());
}

#[test]
fn distance_rigidity_merges_coincident_points() {
    let sk = examples::polygon_chain(5, 50.0);
    assert_eq!(distance_rigidity(&sk).0.len(), 0);
    let mut sk = Sketch::new();
    let l1 = sk.line_xy(0.0, 0.0, 10.0, 0.0, "a");
    let l2 = sk.line_xy(10.0, 0.0, 5.0, 8.0, "b");
    let l3 = sk.line_xy(5.0, 8.0, 0.0, 0.0, "c");
    for (a, b) in [(l1, l2), (l2, l3), (l3, l1)] {
        let p = sk.lines[a].p2 as usize;
        let q = sk.lines[b].p1 as usize;
        sk.add(Constraint::coincident(EntRef::point(p), EntRef::point(q)));
    }
    for l in [l1, l2, l3] {
        let (p, q) = (sk.lines[l].p1 as usize, sk.lines[l].p2 as usize);
        let d = sk.line_length(l);
        sk.add(Constraint::distance(EntRef::point(p), EntRef::point(q), d));
    }
    let (clusters, red) = distance_rigidity(&sk);
    assert_eq!(clusters.len(), 1);
    assert_eq!(clusters[0].len(), 6);
    assert!(red.is_empty());
}

#[test]
fn under_params_are_per_axis_not_per_point() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(0.0, 10.0, true, "b");
    let p = sk.point(0.0, 4.0, false, "p");
    let l = sk.line(a, b);
    sk.add(Constraint::new(
        CKind::PointOnLine,
        vec![
            Arg::Ent(EntRef::point(p)),
            Arg::Ent(EntRef::line(l)),
        ],
    ));
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    let (px, py) = (sk.points[p].x, sk.points[p].y);
    assert!(d.under_params.contains(&py) && !d.under_params.contains(&px));
}

#[test]
fn conflict_set_on_a_large_truss_from_good_geometry() {
    let mut sk = examples::truss(30, 20.0, 15.0, true);
    let bad = sk.add(Constraint::distance(EntRef::point(0), EntRef::point(3), 999.0));
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict);
    assert!(d.conflicts.clone().unwrap().contains(&bad));
    let mut sk = examples::truss(30, 20.0, 15.0, true);
    let bad = sk.add(Constraint::distance(EntRef::point(0), EntRef::point(3), 21.0));
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    let c = d.conflicts.clone().unwrap();
    assert!(c.contains(&bad) && (3..=13).contains(&c.len()), "{}", c.len());
}

/// Kernels are not all written to the same power of length: a `Radius` residual is a length, a
/// `Distance` residual a length squared.  Judging both against one `1e-6 * extent²` threshold
/// makes every linear constraint's tolerance grow with the sketch, so on a large sketch two
/// contradictory radii are "solved" and diagnosis sees no conflict.
#[test]
fn a_large_sketch_does_not_loosen_the_linear_constraints() {
    let mut sk = Sketch::new();
    sk.point(0.0, 0.0, true, "a");
    sk.point(1000.0, 1000.0, true, "b"); // extent 1000: scale² would be 1e6
    let c = sk.point(500.0, 500.0, false, "c");
    let ci = sk.circle(c, 50.0, "circle");
    sk.add(Constraint::radius(EntRef::circle(ci), 50.0));
    sk.add(Constraint::radius(EntRef::circle(ci), 50.9));

    let r = solve(&mut sk, SolveOpts::default());
    assert!(!r.success, "contradictory radii reported solved: {r:?}");
    // the residual is reported in the row's own units — a length over the extent — so the
    // 0.45 the two radii cannot agree on reads as 0.45 / 1000
    assert!(r.max_residual > 0.4 / 1000.0, "{r:?}");

    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict, "{d:?}");
    assert_eq!(d.violated.len(), 2, "{:?}", d.violated); // the solve split the difference
    assert!(d.conflicts.is_some(), "no minimal conflict set: {d:?}");
}

/// A consistent duplicate makes a structural over-block that has nothing to do with an
/// infeasibility elsewhere.  Confining the conflict search to the over-block leaves the real
/// conflict among the constraints held fixed, so no candidate can ever be satisfied and the first
/// one tried is reported — here, a harmless second `Horizontal`.
#[test]
fn the_conflict_search_is_not_confined_to_the_over_block() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, false, "a");
    let b = sk.point(10.0, 0.0, false, "b");
    let ln = sk.line(a, b);
    let h1 = level(&mut sk, ln, "v");
    let h2 = level(&mut sk, ln, "v");

    // an unrelated, genuinely impossible triangle: 1 + 1 < 10
    let p = sk.point(100.0, 0.0, false, "p");
    let q = sk.point(101.0, 0.0, false, "q");
    let r = sk.point(100.5, 1.0, false, "r");
    let d1 = sk.add(Constraint::distance(EntRef::point(p), EntRef::point(q), 1.0));
    let d2 = sk.add(Constraint::distance(EntRef::point(q), EntRef::point(r), 1.0));
    let d3 = sk.add(Constraint::distance(EntRef::point(p), EntRef::point(r), 10.0));

    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict, "{d:?}");
    let conflicts = d.conflicts.clone().expect("a conflict set");
    assert!(!conflicts.is_empty(), "{d:?}");
    for c in &conflicts {
        assert!(*c != h1 && *c != h2, "blamed a harmless Horizontal: {conflicts:?}");
        assert!([d1, d2, d3].contains(c), "unexpected culprit {c}: {conflicts:?}");
    }
    // the over-block is still reported for what it is
    assert!(d.over.contains(&h1) || d.over.contains(&h2), "{:?}", d.over);
}

/// Diagnosis runs after every edit, so its bookkeeping has to stay linear in the constraint
/// count.  This is the same answer as the small cases, at a size where a per-constraint scan of
/// the constraint list would show.
#[test]
fn diagnosis_scales_to_a_large_sketch() {
    let mut sk = examples::truss(40, 20.0, 15.0, true);
    assert!(sk.constraints.len() > 150, "{}", sk.constraints.len());
    let d = diagnose(&mut sk, DiagnoseOptions { numeric: Some(false), ..Default::default() });
    assert_eq!(d.status, State::Well, "{}", summary(&d));
    assert_eq!(d.dof, 0);
    assert!(d.violated.is_empty());
    assert_eq!(d.components.len(), 1);
    // every row that moves something: not `use std`'s axes, held outright
    let moving = sk.hard_constraints().iter()
        .filter(|c| c.params(&sk).iter().any(|&p| !sk.params[p as usize].fixed)).count();
    assert_eq!(d.components[0].constraints.len(), moving);
}

/// A line through a point on a circle touches it there, at a maximum of the distance from the
/// centre — so `PointOnCircle` and `TangentLineCircle` are first-order dependent at every
/// solution (a double root), and the singular value that says so measures how far the solve
/// stopped from the exact pose, nothing about the rest of the drawing.
fn tangent_at_a_point_on_the_circle(far_dimension: bool) -> Sketch {
    let mut sk = Sketch::new();
    let c = sk.point(0.0, 0.0, true, "C");
    let circle = sk.circle(c, 17.0, "circle");
    let p = sk.point(17.0, 0.0, false, "P");
    let q = sk.point(17.0, 30.0, false, "Q");
    let line = sk.line(p, q);
    sk.add(Constraint::new(
        CKind::Radius,
        vec![Arg::Ent(EntRef::circle(circle)), Arg::Num(17.0)],
    ));
    sk.add(Constraint::point_on_circle(EntRef::point(p), EntRef::circle(circle)));
    sk.add(Constraint::new(
        CKind::TangentLineCircle,
        vec![Arg::Ent(EntRef::line(line)), Arg::Ent(EntRef::circle(circle)), Arg::Int(1)],
    ));
    if far_dimension {
        // a separate figure: one point held hint at a distance from the centre, touching nothing
        let far = sk.point(60.0, 0.0, false, "far");
        sk.add(Constraint::distance(EntRef::point(far), EntRef::point(c), 60.0));
    }
    sk
}

#[test]
fn an_unrelated_dimension_cannot_change_the_verdict() {
    // a rank relative to the largest singular value read the circle as over-constrained when
    // the far dimension's row (a squared distance: gradient 2·60) was in the matrix and as fine
    // without it.  The conditioned Jacobian is dimensionless, the tolerance absolute, and the
    // verdict on the circle is the circle's alone.
    let mut reads = Vec::new();
    for far in [false, true] {
        let mut sk = tangent_at_a_point_on_the_circle(far);
        solve(&mut sk, SolveOpts::default());
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert!(d.over.is_empty(), "far={far}: {:?}", d.over);
        assert_ne!(d.status, State::Over, "far:={far}");
        reads.push((d.geometric_dependency, d.implied.len(), d.n_redundant));
    }
    assert_eq!(reads[0], reads[1]);
}

/// Every coordinate, radius and length dimension times `k`: the same drawing, `k` times the
/// size, and still solved.
fn scaled(sk: &Sketch, k: f64) -> Sketch {
    let mut s = sk.clone();
    for p in s.params.iter_mut() {
        p.value *= k;
    }
    let lengths: Vec<(u32, &'static str)> = s
        .constraints
        .iter()
        .flat_map(|c| {
            c.dimensions()
                .into_iter()
                .filter(|&(_, _, kind)| kind == SpecKind::Length)
                .map(move |(_, name, _)| (c.id, name))
        })
        .collect();
    for (id, name) in lengths {
        let v = s.constraint(id).unwrap().get_num(name).unwrap();
        assert!(s.set_constraint_num(id, name, v * k));
    }
    s
}

#[test]
fn the_verdict_does_not_depend_on_the_drawing_s_size() {
    // the conditioned Jacobian is invariant under a uniform rescale of the drawing, so what the
    // numeric cross-check finds — and files as `over` or `implied` — is the figure's, at any
    // size it is drawn
    let mut over = Sketch::new();
    {
        let p = over.point(0.0, 0.0, true, "p");
        let q = over.point(5.0, 0.0, false, "q");
        let r = over.point(5.0, 5.0, false, "r");
        let (l1, l2) = (over.line(p, q), over.line(q, r));
        over.add(Constraint::distance(EntRef::point(p), EntRef::point(q), 5.0));
        over.add(Constraint::distance(EntRef::point(q), EntRef::point(r), 5.0));
        over.add(Constraint::two_line(CKind::EqualLength, EntRef::line(l1), EntRef::line(l2)));
    }
    let cases = [
        ("altitudes", examples::altitudes()),
        ("rect_fillets", examples::rect_fillets(100.0, 60.0, 10.0, 0.0)),
        ("polygon_chain", examples::polygon_chain(8, 50.0)),
        ("equal_length_over", over),
        ("tangent", tangent_at_a_point_on_the_circle(true)),
    ];
    let verdict = |sk: &mut Sketch| {
        let d = diagnose(sk, DiagnoseOptions::default());
        (d.numeric_rank, d.geometric_dependency, d.over, d.implied, d.status)
    };
    for (name, mut sk) in cases {
        solve(&mut sk, SolveOpts::default());
        let base = verdict(&mut sk);
        for k in [1e3, 0.1] {
            let mut s = scaled(&sk, k);
            assert_eq!(verdict(&mut s), base, "{name} x{k}");
        }
    }
}

#[test]
fn tangency_stated_at_its_contact_is_regular() {
    // the same figure as `tangent_at_a_point_on_the_circle`, stated the new way: the endpoint on
    // the circle, and the tangency *at* that endpoint (the radius perpendicular there).  No
    // double root: full numeric rank, honest DOF, nothing to warn about.
    let mut sk = Sketch::new();
    let c = sk.point(0.0, 0.0, true, "C");
    let circle = sk.circle(c, 17.0, "circle");
    let p = sk.point(17.0, 0.0, false, "P");
    let q = sk.point(17.0, 30.0, false, "Q");
    let line = sk.line(p, q);
    sk.add(Constraint::new(
        CKind::Radius,
        vec![Arg::Ent(EntRef::circle(circle)), Arg::Num(17.0)],
    ));
    sk.add(Constraint::point_on_circle(EntRef::point(p), EntRef::circle(circle)));
    sk.add(Constraint::new(
        CKind::TangentLineCircleAt,
        vec![Arg::Ent(EntRef::line(line)), Arg::Ent(EntRef::circle(circle)), Arg::Str("p1".into())],
    ));
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.numeric_rank, Some(d.structural_rank));
    assert_eq!(d.geometric_dependency, 0);
    assert_eq!(d.shaky, 0);
    assert!(d.warnings.is_empty(), "{:?}", d.warnings);
    // the contact slides around the circle, and the far end slides along the line
    assert_eq!(d.dof, 2);
}

#[test]
fn a_tangential_contact_is_rigid_not_under() {
    // each first-order "motion" is an endpoint swimming along the line — blocked at second
    // order, so the settle test counts it out and the sketch reads as what it is: rigid
    let mut sk = examples::belt_tangency();
    solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "shaky={} numeric={:?} structural={}", d.shaky, d.numeric_rank, d.structural_rank);
    assert_eq!(d.status, State::Well);
    assert!(d.over.is_empty() && d.implied.is_empty());
    assert_eq!(d.geometric_dependency, 0);
    assert!(d.under_params.is_empty(), "{:?}", d.under_params);
}

/// A pose the solver merely stopped at is no verdict.  The four-bar linkage is consistent and
/// full rank; asked to solve in one iteration it does not get there, and what the diagnosis
/// says about that pose is *unsolved* — not a conflict naming three innocent statements, which
/// is what reading the unsatisfied rows as evidence about the geometry did (issue #43).
#[test]
fn a_solve_that_stopped_short_is_unsolved_not_a_conflict() {
    let (prog, _) = crate::common::parse(
        "\
use std
in std.front {
a := point
         d := point
         b := point hint((8, 24))
         c := point hint((52, 30))
         ground_link := line(a, d)
         crank := line(a, b)
         coupler := line(b, c)
         rocker := line(d, c)
         a distance(25) b
         b distance(45) c
         d distance(30) c
         fix((0, 0)) a
         fix((60, 0)) d
         crank angle(70) ground_link
}
",
    );
    let mut sk = gcs_core::program::elaborate(&prog).sketch;
    let r = solve(&mut sk, SolveOpts { max_iter: 1, retry: false, ..SolveOpts::default() });
    assert!(!r.success, "one iteration was enough: {r:?}");
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Unsolved, "{}", summary(&d));
    assert!(!d.violated.is_empty(), "the unsatisfied rows are still reported");
    assert!(d.conflicts.is_none(), "no conflict set is searched for: {:?}", d.conflicts);
    assert!(summary(&d).contains("UNSOLVED"), "{}", summary(&d));
    // entities keep their determination — nothing is painted a conflict, or unsolved
    assert!(d.entity_state.values().all(|&s| s == State::Well), "{:?}", d.entity_state);

    // solved, the same figure is well-constrained and nothing is violated
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{r:?}");
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Well, "{}", summary(&d));
}

/// #43.17 — an entity's own intrinsic rows are not statements in the document and cannot be
/// removed, so "remove one of these" never names one.
#[test]
fn an_intrinsic_row_is_never_a_culprit() {
    let (prog, _) = crate::common::parse(
        "\
use std
use std.place (horizontal)
in std.front {
o := point
         s := point hint((20, 0))
         e := point hint((0, 20))
         a := arc(center: o, start: s, end: e) hint(r: 20)
         radius(20) a
         o distance(20) s
         fix((0, 0)) o
         r0 := horizontal line(o, s)
}
",
    );
    let mut sk = gcs_core::program::elaborate(&prog).sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert!(!d.over.is_empty(), "{}", summary(&d));
    for c in d.over.iter().chain(d.conflicts.iter().flatten()).chain(d.violated.iter()) {
        assert!(!sk.constraint(*c).unwrap().is_intrinsic(), "named an intrinsic row: {}",
                summary(&d));
    }
}

/// #43.18 — the components line is paged like every other list in the summary.
#[test]
fn the_components_line_is_bounded() {
    let (prog, _) = crate::common::parse(
        "use std\nin std.front {\nrepeat 400 as i { p := point hint((i, 0)) }\n}\nfix((0, 0)) p[0]\n");
    let mut sk = gcs_core::program::elaborate(&prog).sketch;
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    let s = summary(&d);
    // 400 points, one grounded: 798 free coordinates and no equation, so 798 components
    assert!(s.contains("798 components"), "{s}");
    assert!(s.contains("… and 786 more"), "{s}");
    assert!(s.len() < 400, "{} chars: {s}", s.len());
}

/// #45.5 — a closure theorem among pure relations is `implied` whether or not the matching saw
/// it.  A determined square with a stated side (the shipped `square.sv` plus `horizontal`) is
/// `Well`, its one dimension named nowhere; the longhand rectangle with two lengths and a fifth
/// right angle is the same figure and the same answer.  Before, the numeric refinement ran only
/// where numeric rank fell below structural, and at DOF 0 the structural over-block — every row
/// touching the cluster — stood as `over`, the side length first.
#[test]
fn a_relation_only_closure_is_implied_at_dof_zero_too() {
    let read = |src: &str| {
        let (prog, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        let dims: Vec<u32> =
            sk.user_constraints().iter().filter(|c| c.kind.has_dimension()).map(|c| c.id).collect();
        (d, dims)
    };
    let (d, dims) = read(
        "use std\nuse std.place (horizontal)\nin std.front {\ncycle 4 {\n (s := line) -> perpendicular equal\n}\n}\n\
         s[0].p1 distance(50) s[0].p2\nfix((0, 0)) s[0].p1\nhorizontal s[0]\n",
    );
    assert_eq!((d.dof, d.status), (0, State::Well), "{}", summary(&d));
    assert!(d.over.is_empty(), "over: {:?}", d.over);
    assert!(!d.implied.is_empty() && dims.iter().all(|c| !d.implied.contains(c)), "{:?}", d.implied);
    let (d, dims) = read(
        "\
use std
use std.place (horizontal)
in std.front {
p := point
q := point hint((40, 0))
r := point hint((40, 40))
s := point hint((0, 40))
a := line(p, q)
b := line(q, r)
c := line(r, s)
d := line(s, p)
horizontal a
a perpendicular b
b perpendicular c
c perpendicular d
d perpendicular a
p distance(40) q
q distance(40) r
fix((0, 0)) p
}
",
    );
    assert_eq!((d.dof, d.status), (0, State::Well), "{}", summary(&d));
    assert!(d.over.is_empty(), "over: {:?}", d.over);
    assert_eq!(dims.len(), 2);
    assert!(dims.iter().all(|c| !d.implied.contains(c)), "{:?}", d.implied);
    // and a redundancy a dimension takes part in is still `over`, at DOF 0 as anywhere
    let (d, dims) = read(
        "use std\nuse std.place (horizontal)\nin std.front {\na := point\nb := point hint((40, 0))\na horizontal b\na distance(40) b\na distance(40) b\nfix((0, 0)) a\n}\n",
    );
    assert_eq!(d.status, State::Over, "{}", summary(&d));
    assert!(dims.iter().all(|c| d.over.contains(c)), "over: {:?}", d.over);
}

/// #45.6 — a radius the source never wrote is computed, never 0: at 0 every on-circle row has
/// no gradient in `r`, so an `arc` with grounded ends and no `hint(r: )` could not solve, and a
/// conflict elsewhere was blamed on the arc's own intrinsic — the first row a search from that
/// pose could not satisfy.  The conflict set names the document's statements and no intrinsic.
#[test]
fn an_unwritten_radius_starts_off_zero_and_a_conflict_names_no_intrinsic() {
    let read = |src: &str| {
        let (prog, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
        e
    };
    let arc = "\
use std
in std.front {
c := point
s := point
e := point
k := arc(center: c, start: s, end: e)
fix((0, 0)) c
fix((10, 0)) s
fix((0, 10)) e
}
";
    let mut sk = read(arc).sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let r = sk.params[sk.arcs[0].radius as usize].value;
    assert!((r - 10.0).abs() < 1e-9, "r := {r}");
    let mut sk = read("use std\nin std.front {\no := point\nc := circle(center: o)\np := point\np coincident c\nfix((0, 0)) o\nfix((10, 0)) p\n}\n").sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let r = sk.params[sk.circles[0].radius as usize].value;
    assert!((r - 10.0).abs() < 1e-9, "r := {r}");
    // a written seed still wins, including a written 0
    let e = read("use std\nin std.front {\nc := point hint((0, 0))\nk := arc(center: c) hint(r: 0)\n}\n");
    assert_eq!(e.sketch.params[e.sketch.arcs[0].radius as usize].value, 0.0);
    // the conflict: a point on the arc at the wrong distance from its centre
    let e = read(&format!("{arc}p := point hint((7, 7))\np coincident k\np distance(5) c\n"));
    let mut sk = e.sketch;
    assert!(!solve(&mut sk, SolveOpts::default()).success);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.status, State::Conflict, "{}", summary(&d));
    let set = d.conflicts.clone().unwrap_or_default();
    let user: Vec<u32> = sk.user_constraints().iter().map(|c| c.id).collect();
    assert_eq!(set.len(), 2, "{set:?}");
    assert!(set.iter().all(|c| user.contains(c)), "an intrinsic was named: {set:?}");
    for c in &sk.constraints {
        assert!(!c.is_intrinsic() || !set.contains(&c.id));
    }
}

/// **Reading only what moves** (`diagnose::movable`, what a round of placing the planes asks): the
/// parameters free as the whole diagnosis says them, whole and part by part — of a theorem among
/// relations (`implied`) and of a dependency through dimensions (`over`) alike.
#[test]
fn reading_only_what_moves_moves_what_the_whole_diagnosis_moves() {
    let mut over = Sketch::new();
    let p = over.point(0.0, 0.0, true, "p");
    let q = over.point(5.0, 0.0, false, "q");
    let r = over.point(5.0, 5.0, false, "r");
    let (l1, l2) = (over.line(p, q), over.line(q, r));
    over.add(Constraint::distance(EntRef::point(p), EntRef::point(q), 5.0));
    over.add(Constraint::distance(EntRef::point(q), EntRef::point(r), 5.0));
    over.add(Constraint::two_line(CKind::EqualLength, EntRef::line(l1), EntRef::line(l2)));
    for mut sk in [examples::altitudes(), over] {
        solve(&mut sk, SolveOpts::default());
        for numeric_max in [gcs_core::diagnose::NUMERIC_MAX, 0] {
            let opts = DiagnoseOptions { numeric_max, ..DiagnoseOptions::default() };
            let full = diagnose(&mut sk, opts);
            assert!(!(full.over.is_empty() && full.implied.is_empty()), "{}", summary(&full));
            assert_eq!(full.by_parts, numeric_max == 0);
            assert!(!full.under_params.is_empty(), "{}", summary(&full));
            assert_eq!(gcs_core::diagnose::movable(&mut sk, numeric_max), full.under_params,
                       "{}", summary(&full));
        }
    }
}

/// **A refused solid is said where the caller asks** (`DiagnoseOptions::refusals`): among the
/// warnings by default, as `solventc` says it; left to the host that builds the objects where it
/// does not — a page, whose pool's workers validate each object they build — and nothing else the
/// diagnosis says changes.
#[test]
#[cfg_attr(not(feature = "solids"), ignore = "it evaluates solids")]
fn a_refused_solid_is_said_among_the_warnings_unless_the_host_says_it() {
    let src = "\
use std
use std.solids
in std.front {
  a := point hint((-0.4, 0))
  b := point hint((0.28, -0.4))
  c := point hint((0.28, 0.38))
  ab := line(a, b)
  bc := line(b, c)
  ca := line(c, a)
}
f1 := face(ab, bc, ca)
b1 := solid(std.solids.Revolution(f1, about: std.x))
";
    let (prog, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let mut sk = e.sketch;
    solve(&mut sk, SolveOpts::default());
    let refusal = "`b1`: the revolution axis crosses the profile";
    let said = diagnose(&mut sk, DiagnoseOptions::default());
    assert!(said.warnings.iter().any(|w| w == refusal), "{:?}", said.warnings);
    let left = diagnose(&mut sk, DiagnoseOptions { refusals: false, ..DiagnoseOptions::default() });
    assert!(!left.warnings.iter().any(|w| w == refusal), "{:?}", left.warnings);
    assert_eq!((left.dof, left.status, left.under_params),
               (said.dof, said.status, said.under_params));
}

/// **A curve traced in space has a state** (#363): a spline over points in space is the curve it
/// is traced as, as free as the worst of its control points — under while one is free, well once
/// every one is held — so it is coloured by state as the figures drawn in a plane are.
#[test]
fn a_spline_in_space_is_as_free_as_its_control_points() {
    use gcs_core::model::EntKind;
    let points = "use std\na := point hint((0, 0, 0))\nb := point hint((10, 20, 5))\n\
                  c := point hint((30, -10, 15))\nd := point hint((40, 10, 0))\n\
                  s := spline(a, b, c, d)\n";
    let state = |src: &str| {
        let mut e = gcs_core::program::elaborate(&crate::common::parsed::prog_of(src));
        let s = e.map.ent_named("s").unwrap();
        assert_eq!(s.kind, EntKind::Traced);
        diagnose(&mut e.sketch, DiagnoseOptions::default()).entity_state.get(&s).copied()
    };
    assert_eq!(state(points), Some(State::Under));
    let held = format!("{points}fix((0, 0, 0)) a\nfix((10, 20, 5)) b\nfix((30, -10, 15)) c\n\
                        fix((40, 10, 0)) d\n");
    assert_eq!(state(&held), Some(State::Well));
}

/// `src` elaborated, solved and diagnosed as `solventc` does.
fn told(src: &str) -> (gcs_core::program::Elaborated, gcs_core::diagnose::Diagnosis) {
    let mut e = gcs_core::program::elaborate(&crate::common::parsed::prog_of(src));
    let settled = solve(&mut e.sketch, SolveOpts::default()).settled();
    let d = diagnose(&mut e.sketch, DiagnoseOptions { settled, ..Default::default() });
    (e, d)
}

/// **An arc held off any circle is the conflict** (#1723): its centre and ends fixed, its ends
/// unequally far from it, what cannot hold is its own rows and no statement.  Told of the arc, with
/// the two distances, and not that every constraint holds.
#[test]
fn an_arc_held_off_any_circle_is_the_conflict() {
    let (e, d) = told("unit mm\nuse std\nin std.top {\n  o := fix((0, 0)) point\n  \
                       s := fix((3, -8)) point\n  t := fix((6, 8)) point\n  \
                       rim := arc(center: o, start: t, end: s)\n}\n");
    let rim = e.map.ent_named("rim").unwrap();
    assert_eq!((d.status, &d.undrawable), (State::Conflict, &vec![rim]));
    assert!(d.conflicts.as_ref().is_some_and(|c| c.is_empty()), "{:?}", d.conflicts);
    assert_eq!(d.entity_state.get(&rim), Some(&State::Conflict));
    let said = gcs_core::diagnose::summary(&d);
    assert!(said.contains("CONFLICT — a figure cannot be drawn") && !said.contains("holds where"),
            "{said}");
    assert_eq!(gcs_core::diagnose::undrawable_text(&e.sketch, rim),
               "its ends are held 10mm and 8.544mm from its centre, and an arc's are at one distance");

    // the same arc a circle passes through is drawn
    let (_, d) = told("unit mm\nuse std\nin std.top {\n  o := fix((0, 0)) point\n  \
                       s := fix((6, -8)) point\n  t := fix((6, 8)) point\n  \
                       rim := arc(center: o, start: t, end: s)\n}\n");
    assert!(d.undrawable.is_empty() && d.unshaped.is_empty(), "{}", gcs_core::diagnose::summary(&d));
}

/// **An unsolved figure is not said to hold** (#1723): the pedestal's two arcs share an end, and
/// the seed is by the root the second cannot reach.  From the other they meet, so it is no
/// conflict — and what fails where it stopped is the arcs' own rows, which the summary says.
#[test]
fn an_unsolved_figure_is_not_said_to_hold() {
    let src = include_str!("../../examples/rounds/step.sv")
        .replace("fix((-43, -55)) c10", "fix((-43, -69)) c10");
    let (_, d) = told(&src);
    assert_eq!(d.status, State::Unsolved, "{}", gcs_core::diagnose::summary(&d));
    assert!(d.violated.is_empty() && !d.unshaped.is_empty() && d.undrawable.is_empty());
    let said = gcs_core::diagnose::summary(&d);
    assert!(said.contains("figure(s) one does not") && !said.contains("reads as holding"), "{said}");
}

/// **A motion that settles home is still a motion** (#1723): Bennett's linkage with a shorter bar
/// moves, and stepped along its motion settles back most of the way; so does a stride whose two
/// contacts have come to one dip, its rod then free.  A point where two
/// lines touch a circle at it does not.
#[test]
fn a_motion_that_settles_home_is_still_a_motion() {
    let bennett = gcs_core::examples::source("bennett").unwrap();
    for (was, to) in [("60mm", "48mm"), ("40deg", "50deg")] {
        assert!(bennett.contains(was));
        let (_, d) = told(&bennett.replacen(was, to, 1));
        assert_eq!((d.dof, d.shaky), (1, 0), "{was} -> {to}: {}", gcs_core::diagnose::summary(&d));
    }
    let stride = include_str!("../../examples/generation/stride.sv").replace("\nl := 7.8", "\nl := 11.7");
    let (_, d) = told(&stride);
    assert_eq!((d.dof, d.shaky), (1, 0), "{}", gcs_core::diagnose::summary(&d));
    let (_, d) = told(gcs_core::examples::source("belt_tangency").unwrap());
    assert_eq!((d.dof, d.shaky), (0, 2), "{}", gcs_core::diagnose::summary(&d));
}

/// **A drawing is solved on the root it is drawn on** (#1723): with a pinion of 30 the mate's
/// contact has two roots where its curvature is read, and the solve carried one where a compile
/// finds the other, so the report said "solved" beside an unsatisfied `curvature`, and a claim that
/// holds was refuted.  Read again as a fresh system reads it, every row holds, and the claim does.
#[test]
fn a_drawing_solves_on_the_root_it_is_drawn_on() {
    let mesh = include_str!("../../examples/generation/spur_mesh.sv");
    for r in [20, 27, 30, 32] {
        let (mut e, d) = told(&mesh.replace("\nr1 := 20 ", &format!("\nr1 := {r} ")));
        assert!(d.violated.is_empty() && d.status != State::Unsolved, "{r}: {}",
                gcs_core::diagnose::summary(&d));
        assert_eq!((d.claims_violated.len(), d.claims_theorem.len()), (0, 1), "{r}");
        let mut sys = gcs_core::system::System::new(&e.sketch);
        let z = sys.z0(&e.sketch);
        assert!(sys.max_relative_residual(&z) < 1e-6, "{r}");
        let k = e.map.ent_named("k").unwrap();
        let (x, _) = e.sketch.point_xy(k.i());
        assert!((x - (r as f64 + 3.50933)).abs() < 1e-4, "{r}: {x}");
        assert!(solve(&mut e.sketch, SolveOpts::default()).settled(), "{r}");
    }
}

/// **What is truly blocked stays blocked** (#1723), with the step held: a point between two bars
/// laid straight, whose own sideways motion is the held one and cannot be; and the same with a
/// point swinging about it, a second about that, and one loose: the null space is cut any way
/// between the one motion blocked and the real ones, so no column of it is either.  At every scale
/// and turn the count is the same.
#[test]
fn a_motion_held_where_it_cannot_go_is_blocked() {
    for (span, deg) in [(10.0, 0.0f64), (10.0, 45.0), (10.0, 62.0), (250.0, 30.0)] {
        let (c, s) = (span * deg.to_radians().cos(), span * deg.to_radians().sin());
        let bars = format!("unit mm\nuse std\nin std.front {{\n  a := fix((0, 0)) point\n  \
                            b := fix(({}, {})) point\n  m := point hint(({c}, {s}))\n  \
                            a distance({span}) m\n  b distance({span}) m\n", 2.0 * c, 2.0 * s);
        let (_, d) = told(&format!("{bars}}}\n"));
        assert_eq!((d.dof, d.shaky), (0, 1), "{span} {deg}: {}", gcs_core::diagnose::summary(&d));
        for turn in [20.0f64, 90.0, 155.0] {
            let off = |(x, y): (f64, f64), r: f64, deg: f64| {
                (x + r * deg.to_radians().cos(), y + r * deg.to_radians().sin())
            };
            let q = off((c, s), 0.5 * span, turn);
            let w = off(q, 0.4 * span, turn + 50.0);
            let one = format!("  q := point hint(({}, {}))\n  m distance({}) q\n", q.0, q.1, 0.5 * span);
            let two = format!("{one}  w := point hint(({}, {}))\n  q distance({}) w\n",
                              w.0, w.1, 0.4 * span);
            let loose = format!("{two}  f := point hint(({}, {}))\n", w.1, w.0);
            for (dof, more) in [(1, &one), (2, &two), (4, &loose)] {
                let (_, d) = told(&format!("{bars}{more}}}\n"));
                assert_eq!((d.dof, d.shaky), (dof, 1), "{span} {deg} {turn}: {}",
                           gcs_core::diagnose::summary(&d));
            }
        }
    }
}

/// **How far the screen steps follows what moves** (#1723): a crank and two rods laid in line, a
/// double root, and two short rods swinging from their joint.  Stepped by a part of the drawing's
/// size, a rod shorter than the step swung round past where it set out, and the two rods read as
/// three ways to go and nothing blocked; so one number answered for a drawing and another for the
/// same with a point standing far off.  Whatever the rods' length, and whatever stands beside them,
/// one motion is blocked, two are left, and the three lengths in line are no surplus.
#[test]
fn a_short_rod_beside_a_double_root_hides_nothing() {
    let far = "  f := fix((60, 40)) point\n  g := fix((120, 40)) point\n  fg := line(f, g)\n  \
               horizontal fg\n";
    let farther = "  f := fix((600, 400)) point\n";
    for beside in ["", far, farther] {
        for r in [45.0, 5.0, 3.0, 2.0, 1.0, 0.7, 0.5, 0.3, 0.2, 0.1, 0.05] {
            let (_, d) = told(&format!(
                "unit mm\nuse std\nuse std.place (horizontal)\nin std.front {{\n  o := fix((0, 0)) point\n  \
                 q := fix((20, 0)) point\n  a := point hint((10, 0))\n  b := point hint((45, 0))\n  \
                 crank := line(o, a)\n  horizontal crank\n  o distance(10mm) a\n  \
                 a distance(35mm) b\n  q distance(25mm) b\n  s := point hint((45, {r}))\n  \
                 t := point hint((45, -{r}))\n  b distance({r}mm) s\n  b distance({r}mm) t\n\
                 {beside}}}\n"));
            assert_eq!((d.dof, d.shaky, d.over.len()), (2, 1, 0), "{r} beside `{beside}`: {}",
                       gcs_core::diagnose::summary(&d));
        }
    }
}

/// **What is broken is said, where it is no equation** (#1723): a drawing whose equations hold and
/// whose bound along a curve, or whose stated orientation, does not is unsolved for that, and its
/// summary said that every constraint reads as holding.
#[test]
fn an_unsolved_drawing_says_what_is_broken() {
    for (src, was, to, what) in [
        (include_str!("../../examples/generation/level_stride.sv"),
         "band := 0.25mm", "band := 0.2mm", "1 bound(s) do not"),
        (include_str!("../../examples/peaucellier_rail.sv"),
         "crank := 40", "crank := 20", "2 stated orientation(s) do not"),
        (include_str!("../../examples/lofts/square_to_circle.sv"),
         "over (0, 1)", "over (0, 2)", "constraint(s) hold only of a figure that is degenerate"),
    ] {
        assert!(src.contains(was), "{was}");
        let (_, d) = told(&src.replacen(was, to, 1));
        let said = gcs_core::diagnose::summary(&d);
        assert_eq!(d.status, State::Unsolved, "{said}");
        assert!(said.contains(what) && !said.contains("reads as holding"), "{said}");
    }
}
