//! What the benchmark reads still elaborates (`src/bin/bench/documents.rs`).  The `bench` binary is
//! run by hand, so a document in it that the language had moved on from was found by whoever next
//! timed something: its run of bites went on saying `solid(…, from:, to:)` after that was refused.
#[path = "../src/bin/bench/documents.rs"]
pub(crate) mod documents;

#[test]
fn every_document_the_benchmark_reads_elaborates() {
    let mut read = vec![
        ("contact".to_string(), documents::CONTACT.to_string()),
        ("bores".to_string(), documents::BORES.to_string()),
        ("conrod".to_string(), documents::CONROD.to_string()),
        ("bites".to_string(), documents::bites(6)),
    ];
    for traced in [true, false] {
        let how = if traced { "traced" } else { "copied" };
        read.extend([1, 6].map(|n| (format!("{how} {n}"), documents::coupler(n, traced))));
        read.extend([true, false].map(|ccw| (format!("{how} ridden"), documents::ridden(traced, ccw))));
    }
    read.push(("chains".to_string(), documents::chains(8, 2)));
    let casting = documents::casting();
    assert_eq!(casting.len(), 8, "as drawn, cored, and six rounds");
    read.extend(casting);
    for (name, src) in read {
        let (prog, errs, _) = gcs_core::library::parse_linked(&src);
        assert!(errs.is_empty(), "{name}: {errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        let wrong: Vec<_> = e.errors().map(|d| d.message.clone()).collect();
        assert!(wrong.is_empty(), "{name}: {wrong:?}");
    }
    // the two ways to hold a coupler curve to its points are one drawing: the same lengths
    let lengths = |traced: bool| {
        let (prog, _, _) = gcs_core::library::parse_linked(&documents::coupler(6, traced));
        let mut e = gcs_core::program::elaborate(&prog);
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).settled());
        ["r", "l", "k", "g", "a", "h"].map(|n| {
            let p = e.sketch.free_vars.iter().find(|(k, _)| *k == n).expect("a length").1;
            e.sketch.params[*p as usize].value
        })
    };
    for how in [true, false] {
        for (got, want) in lengths(how).iter().zip([10.0, 35.0, 25.0, 40.0, 17.5, 12.0]) {
            assert!((got - want).abs() < 1e-6, "{how}: {got} and not {want}");
        }
    }
    // and nothing timed says a document of its own
    let bench = include_str!("../src/bin/bench.rs");
    assert!(!bench.contains(".sv\")") && !bench.contains("use std\n"),
            "a document the benchmark reads belongs in bench/documents.rs");
}
