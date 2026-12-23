//! The solver without its evaluator of solids: `gcs-core` built with `default-features = false`,
//! which is what a program that only solves constraints imports.
//!
//!     cargo test --manifest-path rust/Cargo.toml -p gcs-core --no-default-features \
//!         --test unevaluated
//!
//! A binary of its own, for the feature is the whole build's: the core's suite evaluates solids in
//! nearly every file.  With the feature on this one is empty.  It holds two things: the solver's
//! own tests, the suite's files read here again, pass as they do there; and a solid is refused by
//! name wherever one would be evaluated, never passed over.  What the build links is the other
//! half, `scripts/solver-size.sh`.
#![cfg(not(feature = "solids"))]

#[path = "../common/mod.rs"]
#[allow(dead_code)]
mod common;

#[path = "../block_solve.rs"]
mod block_solve;
#[path = "../decompose.rs"]
mod decompose;
#[path = "../diagnose.rs"]
mod diagnose;
#[path = "../examples_sv.rs"]
mod examples_sv;
#[path = "../measured.rs"]
mod measured;
#[path = "../program.rs"]
mod program;
#[path = "../smoke.rs"]
mod smoke;
#[path = "../witness.rs"]
mod witness;

mod refused;
