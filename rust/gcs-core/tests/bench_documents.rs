//! What the benchmark reads still elaborates (`src/bin/bench/documents.rs`).  The `bench` binary is
//! run by hand, so a document in it that the language had moved on from was found by whoever next
//! timed something: its run of bites went on saying `solid(…, from:, to:)` after that was refused.
#[path = "../src/bin/bench/documents.rs"]
mod documents;

#[test]
fn every_document_the_benchmark_reads_elaborates() {
    let mut read = vec![
        ("contact".to_string(), documents::CONTACT.to_string()),
        ("bores".to_string(), documents::BORES.to_string()),
        ("conrod".to_string(), documents::CONROD.to_string()),
        ("bites".to_string(), documents::bites(6)),
    ];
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
    // and nothing timed says a document of its own
    let bench = include_str!("../src/bin/bench.rs");
    assert!(!bench.contains(".sv\")") && !bench.contains("use std\n"),
            "a document the benchmark reads belongs in bench/documents.rs");
}
