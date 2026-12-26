//! **A distance the drawing finds is a length**: `a distance(d) b` over an unknown `d` is
//! `|a − b| − d` (specification §9.2's own row), which no negative `d` meets, wherever the solve
//! starts.  Squared, as a stated distance's row is, `−d` met it too: the length came out negative
//! by its hint, a bound that read it held for nothing, and a drawing no length satisfies solved.
use gcs_core::diagnose::{diagnose, summary, DiagnoseOptions, Diagnosis, State};
use gcs_core::model::Sketch;
use gcs_core::solve::{solve, SolveOpts, SolveResult};

use crate::common::build;

/// `a` and `b`, 5 mm apart, `c` near them, and `body` over a length `d` begun at `hint` mm:
/// solved, diagnosed, and what `d` came to.
fn drawn(hint: f64, body: &str) -> (Sketch, SolveResult, Diagnosis, f64) {
    let e = build(&format!(
        "unit mm\nuse std\nin std.front {{\na := fix((0, 0)) point\nb := fix((3mm, 4mm)) point\n\
         c := point hint((2, 1))\ne := point hint((1, 3))\n}}\n\
         param d: Length hint({hint}mm)\n{body}"));
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions { settled: r.settled(), ..Default::default() });
    let at = sk.params[sk.free_vars["d"] as usize].value;
    (sk, r, d, at)
}

#[test]
fn a_length_is_found_whatever_its_hint() {
    for hint in [-20.0, -5.0, -1.0, 0.0, 1.0, 5.0, 20.0] {
        let (_, r, _, d) = drawn(hint, "a distance(d) b\n");
        assert!(r.settled() && (d - 5.0).abs() < 1e-9, "from {hint}: {} {d}", r.outcome());
        // read by a scale and an offset, it is the reading that is the length
        let (_, r, _, d) = drawn(hint, "a distance(2 * d - 20mm) b\n");
        assert!(r.settled() && (d - 12.5).abs() < 1e-9, "from {hint}: {} {d}", r.outcome());
    }
}

#[test]
fn a_length_is_found_in_space() {
    for hint in [-20.0, -1.0, 0.0, 20.0] {
        let e = build(&format!(
            "unit mm\nuse std\na := fix((0mm, 0mm, 0mm)) point\nb := fix((2mm, 3mm, 6mm)) point\n\
             param d: Length hint({hint}mm)\na distance(d) b\n"));
        let mut sk = e.sketch.clone();
        let r = solve(&mut sk, SolveOpts::default());
        let d = sk.params[sk.free_vars["d"] as usize].value;
        assert!(r.settled() && (d - 7.0).abs() < 1e-9, "from {hint}: {} {d}", r.outcome());
    }
}

/// `c` is within `d` of `a`, `d` the 5 mm between `a` and `b`: at `−5` nothing is within it.
#[test]
fn a_bound_over_a_found_length_reads_a_length() {
    for hint in [-20.0, -1.0, 1.0, 20.0] {
        let (_, r, dg, d) = drawn(hint, "a distance(d) b\na distance(<= d) c\nb distance(1mm) c\n\
                                         a distance(4.5mm, along: v) c\n");
        assert!(r.settled() && (d - 5.0).abs() < 1e-9, "from {hint}: {} {d}", r.outcome());
        assert!(dg.bounds_violated.is_empty());
    }
}

/// `c` is `d` from `a` and `d` along `u` from `b`: only `d = −3` meets both.  It solved to that;
/// now it fails, and the distance is what is named, with why.  Nor does it solve with `c` and `d` gone
/// off together, where the two come within 1.5 mm at any size and that reads as nothing.
#[test]
fn a_length_met_only_below_nothing_is_said() {
    for hint in [-3.0, -1.0, 1.0] {
        let (sk, r, dg, at) = drawn(hint, "a distance(d) c\nb distance(d, along: u) c\n\
                                          c distance(1mm, along: v) b\n");
        assert!(!r.settled(), "from {hint}: {} with `d` at {at}", r.outcome());
        assert_eq!(dg.status, State::Conflict, "from {hint}: {}", summary(&dg));
        let [(id, why)] = &dg.out_of_reach[..] else {
            panic!("from {hint}: {:?}", dg.out_of_reach)
        };
        assert_eq!(sk.constraint(*id).unwrap().kind.name(), "Distance");
        assert_eq!(why, "the solve meets it only at -3mm, and no length is negative");
        assert_eq!((&dg.negative, &dg.conflicts), (&vec![*id], &Some(vec![*id])));
        assert!(summary(&dg).contains("CONFLICT — met only by a length below nothing"));
    }
}

/// A rhombus from scattered starts, its side begun below nothing: it is met at −12 and at 12, so
/// where the solve stops short it is the start that failed, and no distance is said to be at fault.
#[test]
fn a_length_another_start_finds_is_no_conflict() {
    let e = build(
        "unit mm\nuse std\nin std.front {\na := fix((0, 0)) point\nb := fix((30mm, 0mm)) point\n\
         c := point hint((12, 17))\ne := point hint((20, 5))\n}\nparam d: Length hint(7mm)\n\
         a distance(d) c\nc distance(d) e\ne distance(d) b\na distance(8mm, along: v) c\n\
         c distance(12mm) e\n");
    let sk = e.sketch;
    let mut stopped = 0;
    for seed in 0..150 {
        let mut sk = sk.clone();
        let mut rng = gcs_core::rng::Rng::new(seed);
        for i in gcs_core::system::System::new(&sk).free.clone() {
            sk.params[i as usize].value += rng.normal(0.0, 15.0);
        }
        // as far below nothing as a hint may put it
        let d = &mut sk.params[sk.free_vars["d"] as usize].value;
        *d = -d.abs();
        let r = solve(&mut sk, SolveOpts::default());
        let d = sk.params[sk.free_vars["d"] as usize].value;
        if r.settled() {
            assert!((d - 12.0).abs() < 1e-6, "seed {seed}: {d}");
            continue;
        }
        stopped += 1;
        let dg = diagnose(&mut sk, DiagnoseOptions { settled: false, ..Default::default() });
        assert!(dg.negative.is_empty() && dg.status == State::Unsolved, "seed {seed}: {:?}",
                dg.out_of_reach);
    }
    assert!(stopped > 0, "no start stopped short: nothing was judged");
}
