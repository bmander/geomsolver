//! The four predicates with their answers proved, as this build has them: the proved crates
//! themselves (`//predicates`, over `//exact` and `//signs`), compiled by the compiler that
//! checked their proofs.  `rust/cad-kernel/src/util/proved.rs` is this module in the kernel,
//! where cargo compiles the same code with its contracts dropped (`extract.py`).
pub use ::predicates::{in_circle,orient2,orient3,power};
