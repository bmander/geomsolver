//! The subset of `rust/cad-kernel/src/util/mod.rs` this spike ports: the elementary functions, the
//! vectors, intervals, exact expansions and the filtered predicates over them, roots, the dense
//! linear algebra, and what those name.  `proved` alone is not the kernel's file: there it is the
//! proved predicates extracted to Rust, and here it is the proved crates.
pub mod expansion;
pub mod fmath;
pub mod interval;
pub mod linalg;
pub mod predicates;
pub mod proved;
pub mod quadrature;
pub mod rng;
pub mod roots;
pub mod space;
pub mod taylor;
pub mod model;
pub mod union_find;
